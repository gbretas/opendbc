import copy
from opendbc.car import Bus, create_button_events, structs
from opendbc.can.parser import CANParser
from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.interfaces import CarStateBase
from opendbc.car.gwm.values import DBC, CAR, flex_engage
from opendbc.car.gwm.gwmcan import GWM_MK4_RX_COUNTER
from opendbc.car.gwm.mk4_stalk import Mk4StalkGestures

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
MK4_ENGAGE_MIN_SPEED = 0.5  # m/s
MK4_LANE_CHANGE_MIN_SPEED = 20 * CV.MPH_TO_MS  # LANE_CHANGE_SPEED_MIN in openpilot's desire_helper.py


class Mk4Scroll:
  """One direction of the wheel scroll: a click in, MK4_SCROLL_HOLD frames of a pressed button out"""
  def __init__(self):
    self.hold = 0
    self.idle = MK4_SCROLL_DEBOUNCE  # frames since the last pulse
    self.pressed = False

  def update(self, pulse) -> bool:
    if pulse and self.idle >= MK4_SCROLL_DEBOUNCE:
      self.hold = self.hold + MK4_CRUISE_LONG_PRESS if self.pressed else MK4_SCROLL_HOLD
    self.idle = 0 if pulse else min(self.idle + 1, MK4_SCROLL_DEBOUNCE)
    self.pressed = self.hold > 0
    self.hold = max(0, self.hold - 1)
    return self.pressed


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
    self.acc_brake_seen = False

    # MK3 stalk
    self.prev_activation_lever_pulled = False
    self.main_on = False
    self.steer_pressed_latched = False
    self.lc_nudge_frames = 0

    # MK4 stalk and wheel buttons
    self.stalk_gestures = Mk4StalkGestures()
    self.gentle_pull = False  # in this step, flex engage only
    self.scroll_up = Mk4Scroll()
    self.scroll_down = Mk4Scroll()
    self.prev_speed_up = False
    self.prev_speed_down = False
    self.prev_cancel = False
    self.prev_gear_all_d = False   # every DRIVE_GEAR frame of the last step was D

  def update(self, can_parsers) -> structs.CarState:
    cp = can_parsers[Bus.main]
    cp_cam = can_parsers[Bus.cam]
    ret = structs.CarState()
    mk4 = self.CP.carFingerprint == CAR.GWM_HAVAL_H6_MK4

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
    # the wheels alone, as the panda's vehicle_moving
    ret.standstill = abs(ret.vEgoRaw) < 1e-3

    # 0 fault. The camera ending its own ACC (4 letting go, 1 inactive) is not one: openpilot goes on, only the driver ends it
    ret.accFaulted = cp_cam.vl["ACC"]["CRUISE_STATE_2"] == 0
    # not confirmed as the set speed with the stock ACC
    ret.cruiseState.speed = cp_cam.vl["ACC"]["ACC_SPEED_SELECTION"] * CV.KPH_TO_MS if self.CP.openpilotLongitudinalControl else -1

    # magnitude and side, positive is left
    stalk = cp.vl["STEER_AND_AP_STALK"]
    ret.steeringAngleDeg = stalk["STEERING_ANGLE"] * (-1 if stalk["STEERING_DIRECTION"] else 1)
    ret.steeringRateDeg = stalk["STEERING_RATE"] * (-1 if stalk["RATE_DIRECTION"] else 1)
    ret.steeringTorque = cp.vl["RX_STEER_RELATED"]["B_RX_DRIVER_TORQUE"]

    # set for a frame or a few in normal driving on the MK4: a fault only once it holds for 1 s
    self.eps_fault_frames = self.eps_fault_frames + 1 if cp.vl["RX_STEER_RELATED"]["EPS_FAULT_PERMANENT"] else 0
    ret.steerFaultTemporary = self.eps_fault_frames > 100

    ret.leftBlinker, ret.rightBlinker = self.update_blinker_from_lamp(50, cp.vl["LIGHTS"]["LEFT_TURN_SIGNAL"],
                                                                      cp.vl["LIGHTS"]["RIGHT_TURN_SIGNAL"])
    ret.doorOpen = any([cp.vl["DOOR_DRIVER"]["DOOR_REAR_RIGHT_OPEN"],
                        cp.vl["DOOR_DRIVER"]["DOOR_FRONT_RIGHT_OPEN"],
                        cp.vl["DOOR_DRIVER"]["DOOR_REAR_LEFT_OPEN"],
                        cp.vl["DOOR_DRIVER"]["DOOR_DRIVER_OPEN"]])
    ret.seatbeltUnlatched = cp.vl["SEATBELT"]["SEAT_BELT_DRIVER_STATE"] != 0
    ret.leftBlindspot = cp.vl["RADAR_BEHIND"]["BSM_LEFT"] > 0
    ret.rightBlindspot = cp.vl["RADAR_BEHIND"]["BSM_RIGHT"] > 0

    ret.brakePressed = cp.vl["BRAKE2"]["PEDAL_BRAKE_PRESSED"] != 0
    if mk4:
      # not GAS_PEDAL_CMD: it idles at ~3.5%
      ret.gasPressed = cp.vl["GAS_PEDAL"]["GAS_PEDAL_USER"] > 0
      ret.brakePressed = ret.brakePressed or cp.vl["GAS_PEDAL"]["BRAKE_PRESSED"] != 0
      ret.gearShifter = GEAR_MAP.get(int(cp.vl["DRIVE_GEAR"]["DRIVE_MODE_GEAR_REAL"]), GearShifter.unknown)
      # B_RX_EPS_TORQUE is always 0
      ret.steeringTorqueEps = ret.steeringTorque
      ret.steeringPressed = self.update_steering_pressed_mk4(ret)
      self.update_cruise_mk4(ret, cp)
      # at 0 the car takes the ACC's gas but not its brake. Only once it was seen at 1: known from PHEV19 logs alone
      acc_brake_ready = cp.vl["BRAKE"]["ACC_BRAKE_READY"] != 0
      self.acc_brake_seen |= acc_brake_ready
      ret.carFaultedNonCritical = self.acc_brake_seen and not acc_brake_ready
    else:
      ret.gasPressed = cp.vl["CAR_OVERALL_SIGNALS2"]["GAS_POSITION"] > 0
      ret.gearShifter = GEAR_MAP.get(int(cp.vl["CAR_OVERALL_SIGNALS"]["DRIVE_MODE"]), GearShifter.unknown)
      ret.steeringTorqueEps = cp.vl["RX_STEER_RELATED"]["B_RX_EPS_TORQUE"]
      ret.steeringPressed = abs(ret.steeringTorque) > 50

      # as the panda: a fresh pull with the brake up
      lever_pulled = stalk["AP_ENABLE_COMMAND"] != 0
      if lever_pulled and not self.prev_activation_lever_pulled:
        self.main_on = True
      if stalk["AP_CANCEL_COMMAND"] or ret.brakePressed:
        self.main_on = False
      self.prev_activation_lever_pulled = lever_pulled
      ret.cruiseState.available = self.main_on
      ret.cruiseState.enabled = self.main_on

    return ret

  def update_steering_pressed_mk4(self, ret) -> bool:
    torque = abs(ret.steeringTorque)
    blinker_dir = int(ret.leftBlinker) - int(ret.rightBlinker)  # +1 left, -1 right, as the torque
    nudge = ret.steeringTorque * blinker_dir > 0 and ret.vEgo >= MK4_LANE_CHANGE_MIN_SPEED
    self.lc_nudge_frames = self.lc_nudge_frames + 1 if nudge and torque > MK4_STEER_PRESSED_LC_ON else 0
    if self.steer_pressed_latched:
      self.steer_pressed_latched = torque > (MK4_STEER_PRESSED_LC_OFF if nudge else MK4_STEER_PRESSED_OFF)
    else:
      self.steer_pressed_latched = torque > MK4_STEER_PRESSED_ON or self.lc_nudge_frames >= MK4_STEER_PRESSED_LC_FRAMES
    return self.steer_pressed_latched

  def update_cruise_mk4(self, ret, cp) -> None:
    """openpilot's own cruise (pcmCruise=False). vl_all has every frame of the step: a gesture or a click can be a single one"""
    # vl first: it is what subscribes the parser to the message
    stalk, gear_stalk, buttons = cp.vl["STEER_AND_AP_STALK"], cp.vl["GEAR_STALK"], cp.vl["WHEEL_ACC_BUTTONS"]
    stalk_all, gear_stalk_all, buttons_all = cp.vl_all["STEER_AND_AP_STALK"], cp.vl_all["GEAR_STALK"], cp.vl_all["WHEEL_ACC_BUTTONS"]
    # a brake released within the step is a cancel too: the panda ended controls on its press
    brake_any = ret.brakePressed or any(cp.vl_all["BRAKE2"]["PEDAL_BRAKE_PRESSED"]) or any(cp.vl_all["GAS_PEDAL"]["BRAKE_PRESSED"])
    # a light UP shows only on GEAR_STALK
    cancel = bool(stalk["AP_CANCEL_COMMAND"] or any(stalk_all["AP_CANCEL_COMMAND"]) or gear_stalk["STALK_UP"] or
                  any(gear_stalk_all["STALK_UP"]) or (brake_any and not ret.brakePressed))

    # engaged by the DOWN gestures (mk4_stalk). DOWN is also the N->D shift, so it counts only in D: every gear frame of this step
    # and the last, as N and back to D in one step is a shift
    in_d = ret.gearShifter == GearShifter.drive
    gear_all_d = in_d and all(g == 1 for g in cp.vl_all["DRIVE_GEAR"]["DRIVE_MODE_GEAR_REAL"])
    gentle, engage, held = self.stalk_gestures.update(gear_stalk_all["GEAR_STALK_POSITION"], brake=brake_any, brake_last=ret.brakePressed,
                                                      cancel=cancel, gear_d=gear_all_d and self.prev_gear_all_d,
                                                      counters_ok=all(cp.message_states[a].counter_fail == 0 for a in GWM_MK4_RX_COUNTER))
    self.prev_gear_all_d = gear_all_d
    moving = ret.vEgoRaw > MK4_ENGAGE_MIN_SPEED
    flex = flex_engage(self.CP)
    # stopped, it is ignored: the ACC may be holding the brake. Both steps, so that the panda saw the car stopped too
    self.gentle_pull = gentle and flex and not (ret.standstill and self.out.standstill)
    gestures = ((ButtonType.lkas, self.gentle_pull), (ButtonType.setCruise, engage and moving), (ButtonType.resumeCruise, held and moving and flex))

    speed_up = self.scroll_up.update(buttons["AP_INCREASE_SPEED_COMMAND"] or any(buttons_all["AP_INCREASE_SPEED_COMMAND"]))
    speed_down = self.scroll_down.update(buttons["AP_DECREASE_SPEED_COMMAND"] or any(buttons_all["AP_DECREASE_SPEED_COMMAND"]))
    ret.buttonEvents = [
      *(structs.CarState.ButtonEvent(pressed=pressed, type=button) for button, done in gestures if done for pressed in (True, False)),
      *create_button_events(speed_up, self.prev_speed_up, {1: ButtonType.accelCruise}),
      *create_button_events(speed_down, self.prev_speed_down, {1: ButtonType.decelCruise}),
      *create_button_events(cancel, self.prev_cancel, {1: ButtonType.cancel}),
    ]
    self.prev_speed_up, self.prev_speed_down, self.prev_cancel = speed_up, speed_down, cancel
    ret.cruiseState.available = in_d and not ret.accFaulted

  def update_button_enable(self, buttonEvents):
    # with flex engage, selfdrived decides what each gesture turns on
    return not self.CP.pcmCruise and any(b.type == ButtonType.setCruise and b.pressed for b in buttonEvents) and not flex_engage(self.CP)

  @staticmethod
  def get_can_parsers(CP):
    return {
      Bus.main: CANParser(DBC[CP.carFingerprint][Bus.pt], [], 0),
      Bus.cam: CANParser(DBC[CP.carFingerprint][Bus.pt], [], 2),
    }
