from opendbc.car import Bus, create_button_events, structs
from opendbc.can.parser import CANParser
from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.interfaces import CarStateBase
from opendbc.car.gwm.values import DBC, CAR
from opendbc.car.gwm.gwmcan import GWM_MK4_RX_COUNTER
from opendbc.car.gwm.mk4_stalk import Mk4StalkGestures, mk4_stalk_cancel
import copy

GearShifter = structs.CarState.GearShifter
ButtonType = structs.CarState.ButtonEvent.Type

GEAR_MAP = {0: GearShifter.park, 1: GearShifter.drive, 2: GearShifter.neutral, 3: GearShifter.reverse}

# The MK4's wheel scroll is a ~50 ms click. VCruiseHelper steps 1 km/h on a short press and 5 km/h on a long one, so each
# click is held for exactly one 5 km/h step, as the stock ACC's. Clicks during a hold add up.
MK4_CRUISE_LONG_PRESS = 50  # frames, CRUISE_LONG_PRESS in openpilot's cruise.py
MK4_SCROLL_HOLD = MK4_CRUISE_LONG_PRESS + 4
# the camera takes two pulses 49 ms apart as one click, and 455 ms apart as two
MK4_SCROLL_DEBOUNCE = 15  # frames

# The EPS reaction alone reads up to ~140 in curves, hands off: steeringPressed starts above it. mk4_lat_latch hands the
# wheel back on its own, earlier thresholds.
MK4_STEER_PRESSED_ON = 155
MK4_STEER_PRESSED_OFF = 120
# Lane change assist starts on steeringPressed toward the blinker: torque that way counts from 110, before the latch takes
# it as a takeover, once held for 0.1 s (single samples cross 110 about 5 times a minute).
MK4_STEER_PRESSED_LC_ON = 110
MK4_STEER_PRESSED_LC_OFF = 85
MK4_STEER_PRESSED_LC_FRAMES = 10
MK4_LANE_CHANGE_MIN_SPEED = 20 * CV.MPH_TO_MS  # LANE_CHANGE_SPEED_MIN in openpilot's desire_helper.py


class CarState(CarStateBase):
  def __init__(self, CP):
    super().__init__(CP)
    self.steer_and_ap_stalk_msg = {}
    self.eps_stock_values = {}
    # MK4: every frame of this step that the panda blocks and openpilot patches and sends on, each once
    self.eps_stock_raws: list[bytes] = []        # RX_STEER_RELATED (0x147), EPS to camera
    self.steer_cmd_stock_raws: list[bytes] = []  # STEER_CMD (0x12B), camera to EPS
    self.acc_cmd_stock_raws: list[bytes] = []    # ACC_CMD (0x143)
    self.acc_stock_raws: list[bytes] = []        # ACC (0x2AB)
    self.hud_stock_raws: list[bytes] = []        # LATERAL_STATE (0x23D)
    self.acc_stock_raw: bytes | None = None      # the last ACC seen
    self.camera_stock_values = {}
    self.longitudinal_stock_values = {}
    self.hud_stock_values = {}
    self.eps_fault_frames = 0

    # MK3 stalk
    self.prev_activation_lever_pulled = False
    self.pull_ok = False  # no brake or cancel since the pull began
    self.main_on = False
    self.steer_pressed_latched = False
    self.lc_nudge_frames = 0

    # MK4 stalk and wheel buttons
    self.stalk_gestures = Mk4StalkGestures()
    self.prev_speed_up = 0
    self.prev_speed_down = 0
    self.prev_raw_speed_up = 0
    self.prev_raw_speed_down = 0
    self.scroll_up_hold = 0
    self.scroll_down_hold = 0
    self.scroll_up_idle = MK4_SCROLL_DEBOUNCE  # frames since the last pulse
    self.scroll_down_idle = MK4_SCROLL_DEBOUNCE
    self.prev_cancel = 0
    self.prev_gear_all_d = False   # every DRIVE_GEAR frame of the last step was D
    self.prev_front_kph = 0.0      # the slower front wheel at the end of the last step

  def update(self, can_parsers) -> structs.CarState:
    cp = can_parsers[Bus.main]
    cp_cam = can_parsers[Bus.cam]
    ret = structs.CarState()

    self.steer_and_ap_stalk_msg = copy.copy(cp.vl["STEER_AND_AP_STALK"])
    self.eps_stock_values = copy.copy(cp.vl["RX_STEER_RELATED"])
    self.camera_stock_values = copy.copy(cp_cam.vl["STEER_CMD"])
    self.longitudinal_stock_values = copy.copy(cp_cam.vl["ACC_CMD"])
    self.hud_stock_values = copy.copy(cp_cam.vl["LATERAL_STATE"])

    self.parse_wheel_speeds(ret,
      cp.vl["WHEEL_SPEEDS"]["FRONT_LEFT_WHEEL_SPEED"],
      cp.vl["WHEEL_SPEEDS"]["FRONT_RIGHT_WHEEL_SPEED"],
      cp.vl["WHEEL_SPEEDS"]["REAR_LEFT_WHEEL_SPEED"],
      cp.vl["WHEEL_SPEEDS"]["REAR_RIGHT_WHEEL_SPEED"]
    )

    # 0 fault, 1 inactive, 2 available, 3 active
    ret.accFaulted = bool(cp_cam.vl["ACC"]["CRUISE_STATE_2"] == 0)
    ret.cruiseState.speed = cp_cam.vl["ACC"]["ACC_SPEED_SELECTION"] * CV.KPH_TO_MS
    if not self.CP.openpilotLongitudinalControl:
      # not confirmed as the set speed with the stock ACC
      ret.cruiseState.speed = -1

    # the wheels alone, as the panda's vehicle_moving
    ret.standstill = abs(ret.vEgoRaw) < 1e-3

    if self.CP.carFingerprint == CAR.GWM_HAVAL_H6_MK4:
      # not GAS_PEDAL_CMD: it idles at ~3.5%
      ret.gasPressed = cp.vl["GAS_PEDAL"]["GAS_PEDAL_USER"] > 0
    else:
      ret.gasPressed = cp.vl["CAR_OVERALL_SIGNALS2"]["GAS_POSITION"] > 0
    ret.brakePressed = cp.vl["BRAKE2"]["PEDAL_BRAKE_PRESSED"] != 0
    if self.CP.carFingerprint == CAR.GWM_HAVAL_H6_MK4:
      ret.brakePressed = ret.brakePressed or cp.vl["GAS_PEDAL"]["BRAKE_PRESSED"] != 0

    if self.CP.carFingerprint == CAR.GWM_HAVAL_H6_MK4:
      drive_mode = int(cp.vl["DRIVE_GEAR"]["DRIVE_MODE_GEAR_REAL"])
    else:
      drive_mode = int(cp.vl["CAR_OVERALL_SIGNALS"]["DRIVE_MODE"])

    ret.gearShifter = GEAR_MAP.get(drive_mode, GearShifter.unknown)

    # magnitude and side, positive is left
    stalk = cp.vl["STEER_AND_AP_STALK"]
    ret.steeringAngleDeg = stalk["STEERING_ANGLE"] * (-1 if stalk["STEERING_DIRECTION"] else 1)
    ret.steeringRateDeg = stalk["STEERING_RATE"] * (-1 if stalk["RATE_DIRECTION"] > 0 else 1)

    # set for a frame or a few in normal driving on the MK4: a fault only once it holds for 1 s
    self.eps_fault_frames = self.eps_fault_frames + 1 if cp.vl["RX_STEER_RELATED"]["EPS_FAULT_PERMANENT"] else 0
    ret.steerFaultTemporary = self.eps_fault_frames > 100

    # before steeringPressed: the lane change nudge threshold depends on the blinker
    ret.leftBlinker, ret.rightBlinker = self.update_blinker_from_lamp(50, cp.vl["LIGHTS"]["LEFT_TURN_SIGNAL"],
                                                                      cp.vl["LIGHTS"]["RIGHT_TURN_SIGNAL"])
    ret.steeringTorque = cp.vl["RX_STEER_RELATED"]["B_RX_DRIVER_TORQUE"]
    if self.CP.carFingerprint == CAR.GWM_HAVAL_H6_MK4:
      # B_RX_EPS_TORQUE is always 0
      ret.steeringTorqueEps = ret.steeringTorque
    else:
      ret.steeringTorqueEps = cp.vl["RX_STEER_RELATED"]["B_RX_EPS_TORQUE"]
    if self.CP.carFingerprint == CAR.GWM_HAVAL_H6_MK4:
      tq = abs(ret.steeringTorque)
      blinker_dir = int(ret.leftBlinker) - int(ret.rightBlinker)  # +1 left, -1 right (torque + = left)
      nudge = blinker_dir != 0 and ret.steeringTorque * blinker_dir > 0 and ret.vEgo >= MK4_LANE_CHANGE_MIN_SPEED
      self.lc_nudge_frames = self.lc_nudge_frames + 1 if nudge and tq > MK4_STEER_PRESSED_LC_ON else 0
      if self.steer_pressed_latched:
        self.steer_pressed_latched = tq > (MK4_STEER_PRESSED_LC_OFF if nudge else MK4_STEER_PRESSED_OFF)
      else:
        self.steer_pressed_latched = tq > MK4_STEER_PRESSED_ON or self.lc_nudge_frames >= MK4_STEER_PRESSED_LC_FRAMES
      ret.steeringPressed = self.steer_pressed_latched
    else:
      ret.steeringPressed = abs(ret.steeringTorque) > 50

    ret.doorOpen = any([cp.vl["DOOR_DRIVER"]["DOOR_REAR_RIGHT_OPEN"],
                        cp.vl["DOOR_DRIVER"]["DOOR_FRONT_RIGHT_OPEN"],
                        cp.vl["DOOR_DRIVER"]["DOOR_REAR_LEFT_OPEN"],
                        cp.vl["DOOR_DRIVER"]["DOOR_DRIVER_OPEN"]])
    ret.seatbeltUnlatched = bool(cp.vl["SEATBELT"]["SEAT_BELT_DRIVER_STATE"])
    ret.leftBlindspot = bool(cp.vl["RADAR_BEHIND"]["BSM_LEFT"] > 0)
    ret.rightBlindspot = bool(cp.vl["RADAR_BEHIND"]["BSM_RIGHT"] > 0)

    cancel = bool(cp.vl["STEER_AND_AP_STALK"]["AP_CANCEL_COMMAND"])
    if self.CP.carFingerprint == CAR.GWM_HAVAL_H6_MK4:
      # every frame of the step; a light UP shows only on GEAR_STALK
      stalk_up = bool(cp.vl["GEAR_STALK"]["STALK_UP"]) or any(cp.vl_all["GEAR_STALK"]["STALK_UP"])
      cancel = mk4_stalk_cancel(cancel or any(cp.vl_all["STEER_AND_AP_STALK"]["AP_CANCEL_COMMAND"]), stalk_up)
      # a brake released within the step: the panda ended controls on its press
      brake_any = ret.brakePressed or any(cp.vl_all["BRAKE2"]["PEDAL_BRAKE_PRESSED"]) or any(cp.vl_all["GAS_PEDAL"]["BRAKE_PRESSED"])
      cancel = cancel or (brake_any and not ret.brakePressed)

    if self.CP.carFingerprint == CAR.GWM_HAVAL_H6_MK4:
      # openpilot's own cruise (pcmCruise=False), engaged by the DOWN detent (mk4_stalk). DOWN is also the N->D shift, so it
      # counts only in D and moving: every gear frame of this step and the last, as N and back to D in one step is a shift
      gear_all_d = drive_mode == 1 and all(g == 1 for g in cp.vl_all["DRIVE_GEAR"]["DRIVE_MODE_GEAR_REAL"])
      gear_d = gear_all_d and self.prev_gear_all_d
      # every front wheel sample of this step and the last of the one before; the panda does not check the rear block's CRC
      speeds = cp.vl_all["WHEEL_SPEEDS"]
      front_kph = min(cp.vl["WHEEL_SPEEDS"]["FRONT_LEFT_WHEEL_SPEED"], cp.vl["WHEEL_SPEEDS"]["FRONT_RIGHT_WHEEL_SPEED"])
      front_min_kph = min([*speeds["FRONT_LEFT_WHEEL_SPEED"], *speeds["FRONT_RIGHT_WHEEL_SPEED"], front_kph, self.prev_front_kph])
      stalk = cp.vl_all["GEAR_STALK"]
      engage = self.stalk_gestures.update(stalk["GEAR_STALK_POSITION"],
                                          brake=brake_any, brake_last=ret.brakePressed,
                                          cancel=cancel, gear_d=gear_d, moving=front_min_kph * CV.KPH_TO_MS > 0.5,
                                          counters_ok=all(cp.message_states[a].counter_fail == 0 for a in GWM_MK4_RX_COUNTER))

      # a click is one frame
      raw_speed_up = int(bool(cp.vl["WHEEL_ACC_BUTTONS"]["AP_INCREASE_SPEED_COMMAND"])
                         or any(cp.vl_all["WHEEL_ACC_BUTTONS"]["AP_INCREASE_SPEED_COMMAND"]))
      raw_speed_down = int(bool(cp.vl["WHEEL_ACC_BUTTONS"]["AP_DECREASE_SPEED_COMMAND"])
                           or any(cp.vl_all["WHEEL_ACC_BUTTONS"]["AP_DECREASE_SPEED_COMMAND"]))
      if raw_speed_up and not self.prev_raw_speed_up and self.scroll_up_idle >= MK4_SCROLL_DEBOUNCE:
        self.scroll_up_hold = MK4_SCROLL_HOLD if not self.prev_speed_up else self.scroll_up_hold + MK4_CRUISE_LONG_PRESS
      if raw_speed_down and not self.prev_raw_speed_down and self.scroll_down_idle >= MK4_SCROLL_DEBOUNCE:
        self.scroll_down_hold = MK4_SCROLL_HOLD if not self.prev_speed_down else self.scroll_down_hold + MK4_CRUISE_LONG_PRESS
      self.scroll_up_idle = 0 if raw_speed_up else min(self.scroll_up_idle + 1, MK4_SCROLL_DEBOUNCE)
      self.scroll_down_idle = 0 if raw_speed_down else min(self.scroll_down_idle + 1, MK4_SCROLL_DEBOUNCE)
      self.prev_raw_speed_up, self.prev_raw_speed_down = raw_speed_up, raw_speed_down
      speed_up = int(self.scroll_up_hold > 0)
      speed_down = int(self.scroll_down_hold > 0)
      self.scroll_up_hold = max(0, self.scroll_up_hold - 1)
      self.scroll_down_hold = max(0, self.scroll_down_hold - 1)
      ret.buttonEvents = [
        *([structs.CarState.ButtonEvent(pressed=p, type=ButtonType.setCruise) for p in (True, False)] if engage else []),
        *create_button_events(speed_up, self.prev_speed_up, {1: ButtonType.accelCruise}),
        *create_button_events(speed_down, self.prev_speed_down, {1: ButtonType.decelCruise}),
        *create_button_events(int(cancel), self.prev_cancel, {1: ButtonType.cancel}),
      ]
      self.prev_speed_up, self.prev_speed_down = speed_up, speed_down
      self.prev_cancel = int(cancel)
      self.prev_gear_all_d = gear_all_d
      self.prev_front_kph = front_kph

      ret.cruiseState.available = bool(drive_mode == 1) and not ret.accFaulted
    else:
      # engages on the release of the stalk, for a pull that the panda took
      lever_pulled = bool(cp.vl["STEER_AND_AP_STALK"]["AP_ENABLE_COMMAND"])
      if lever_pulled and not self.prev_activation_lever_pulled:
        self.pull_ok = True
      if cancel or ret.brakePressed:
        self.pull_ok = self.main_on = False
      elif not lever_pulled and self.pull_ok:
        self.pull_ok = False
        self.main_on = True
      self.prev_activation_lever_pulled = lever_pulled
      ret.cruiseState.available = self.main_on
      ret.cruiseState.enabled = self.main_on

    return ret

  def update_button_enable(self, buttonEvents):
    if not self.CP.pcmCruise:
      for b in buttonEvents:
        if b.type == ButtonType.setCruise and b.pressed:
          return True
    return False

  @staticmethod
  def get_can_parsers(CP):
    return {
      Bus.main: CANParser(DBC[CP.carFingerprint][Bus.pt], [], 0),
      Bus.cam: CANParser(DBC[CP.carFingerprint][Bus.pt], [], 2),
    }
