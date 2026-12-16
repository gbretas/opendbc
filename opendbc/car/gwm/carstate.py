from opendbc.car import Bus, create_button_events, structs
from opendbc.can.parser import CANParser
from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.interfaces import CarStateBase
from opendbc.car.gwm.values import DBC, CAR
from opendbc.car.gwm.gwmcan import GWM_RX_COUNTER
from opendbc.car.gwm.mk4_stalk import Mk4StalkGestures, mk4_stalk_cancel
import copy

GearShifter = structs.CarState.GearShifter
ButtonType = structs.CarState.ButtonEvent.Type

# MK4 wheel scroll is a momentary ~50 ms click (WHEEL_ACC_BUTTONS byte2, decoded from route 00000101), so the
# shared VCruiseHelper only ever sees a short press = +/-1 km/h. To match the OEM's +/-5 step WITHOUT editing
# shared code, we stretch each click into a synthetic long-press: VCruiseHelper applies +/-5 once its press
# timer crosses CRUISE_LONG_PRESS (50 frames). Holding the synthetic press for 54 frames crosses exactly one
# boundary (one +/-5) and releases in the safe window (timer > 50) so it does NOT also register a spurious +1.
# A new click while still held adds another 50-frame cycle, so rapid clicks accumulate (3 quick clicks -> +/-15).
# There is no separate wheel button on the tapped buses to key this off. Validated offline vs the real
# VCruiseHelper. Cost: the step lands ~0.5 s after the click (the long-press threshold). MK4-only.
MK4_CRUISE_LONG_PRESS = 50  # mirrors CRUISE_LONG_PRESS in selfdrive/car/cruise.py
MK4_SCROLL_HOLD = MK4_CRUISE_LONG_PRESS + 4  # 54
# The camera takes two scroll pulses 49 ms apart as one click (route 1f9 188 s: it went 55->50 while openpilot stepped
# twice, and the cluster stayed 5 km/h above for the rest of the session) and 455 ms apart as two. A pulse that starts
# this soon after the previous one ended is the same click.
MK4_SCROLL_DEBOUNCE = 15  # frames (100 Hz)

# MK4 steeringPressed hysteresis (shared EventName.steerOverride / "take control"):
# route 00000016: eng+lat p90 |tq|~90, real grabs 122–257. Flat threshold 120 chattered at the
# edge and flooded logs/UI when a hand rested near the limit. Enter pressed above 155; leave below 120.
# Hands-off EPS reaction still reaches p99≈127–129 / max≈140 in curves (routes 70/72/73).
# ON must sit above that band so EventName.steerOverride does not soft-disable mid-curve.
# Related driver-torque thresholds, each for its own job: carcontroller OVERRIDE_TORQUE 130 / instant 170
# (hand the wheel back), interface MK4_GRAB_TORQUE 80 (no EPS fault while the driver is steering).
MK4_STEER_PRESSED_ON = 155
MK4_STEER_PRESSED_OFF = 120
# Lane change nudge: with one blinker on, torque toward it counts as pressed from 110 (off < 85). Lane change assist
# (DesireHelper) starts on steeringPressed in the blinker direction, and at 155 it came after the carcontroller latch
# (130) had already handed the wheel to the driver: 23 of 51 blinker episodes never started (fable_round2/lca.out).
MK4_STEER_PRESSED_LC_ON = 110
MK4_STEER_PRESSED_LC_OFF = 85
# ...held for 0.1 s, like the latch's own debounce: one 100 Hz sample over 110 is no nudge (Fable review: crossings of
# 110 happen ~5 times a minute with lateral on; 37 of 118 toward a blinker never reached 155).
MK4_STEER_PRESSED_LC_FRAMES = 10
MK4_LANE_CHANGE_MIN_SPEED = 20 * CV.MPH_TO_MS  # DesireHelper LANE_CHANGE_SPEED_MIN: below it the blinker is a turn


class CarState(CarStateBase):
  def __init__(self, CP):
    super().__init__(CP)
    self.steer_and_ap_stalk_msg = {}
    self.eps_stock_values = {}
    self.eps_stock_raw = None  # MK4: raw bytes of the last EPS RX_STEER_RELATED (0x147) frame, for the camera hands-on keepalive
    self.acc_stock_raw = None  # MK4: raw bytes of camera ACC (0x2AB), for cluster set-speed re-TX
    self.acc_cmd_stock_raw = None  # MK4: raw ACC_CMD (0x143) — packer zeros unmodeled bytes
    self.hud_stock_raw = None  # MK4: raw LATERAL_STATE (0x23D) for cluster/HUD chrome
    self.camera_stock_values = {}
    self.longitudinal_stock_values = {}
    self.hud_stock_values = {}
    self.steer_fault_temporary_counter = 0

    self.is_activation_lever_pulled = False
    self.prev_activation_lever_pulled = False
    self.main_on = False
    self.steer_pressed_latched = False  # MK4 hysteresis for steeringPressed
    self.lc_nudge_frames = 0            # MK4 frames of torque > 110 toward the blinker (lane change nudge debounce)

    # MK4 own-cruise (pcmCruise=False) button/engage state (see update()).
    self.stalk_gestures = Mk4StalkGestures()
    self.prev_speed_up = 0
    self.prev_speed_down = 0
    # synthetic long-press latch so a momentary scroll click steps +/-5 km/h (see MK4_SCROLL_HOLD)
    self.prev_raw_speed_up = 0
    self.prev_raw_speed_down = 0
    self.scroll_up_hold = 0
    self.scroll_down_hold = 0
    self.scroll_up_idle = MK4_SCROLL_DEBOUNCE    # frames since the raw UP pulse ended (saturates)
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

    # CRUISE_STATE_2: 0=fault, 1=inactive, 2=available, 3=active (confirmed MK4).
    # Only 0 is a real fault. 1 (inactive) is normal whenever the stock ACC isn't engaged
    # (e.g. parked) -- treating <2 as a fault fired a permanent "Cruise Fault" while parked
    # and blocked engagement. 0 only ever appears as a 1-frame boot transient in healthy logs.
    ret.accFaulted = bool(cp_cam.vl["ACC"]["CRUISE_STATE_2"] == 0)
    ret.cruiseState.speed = cp_cam.vl["ACC"]["ACC_SPEED_SELECTION"] * CV.KPH_TO_MS
    if not self.CP.openpilotLongitudinalControl:
      # stock-long: ACC_SPEED_SELECTION hasn't been validated as the true OEM setpoint in this mode,
      # so keep the sentinel rather than surface a possibly-bogus set speed
      ret.cruiseState.speed = -1

    if self.CP.carFingerprint == CAR.GWM_HAVAL_H6_MK4:
      # ACC_CMD.STANDSTILL = camera's standstill request (1 only when actually stopped).
      # Secondary source: covers the ~1 km/h rounding floor in the speed signal.
      # The old ACC(0x2ab).STANDSTILL_1 was NOT standstill — it tracks driver lateral
      # override (mirrors A_RX_STEER_REQUESTED==2), so it was 1 whenever hands were on the
      # wheel. Using it here wrongly forced standstill while driving.
      acc_standstill = bool(cp_cam.vl["ACC_CMD"]["STANDSTILL"])
      ret.standstill = abs(ret.vEgoRaw) < 1e-3 or acc_standstill
    else:
      ret.standstill = abs(ret.vEgoRaw) < 1e-3

    if self.CP.carFingerprint == CAR.GWM_HAVAL_H6_MK4:
      # GAS_PEDAL_CMD stays ~3.5% at idle (engine idle control) — use GAS_PEDAL_USER
      # which tracks driver foot position and goes to 0 when foot is off.
      ret.gasPressed = cp.vl["GAS_PEDAL"]["GAS_PEDAL_USER"] > 0
      # any frame of the step, as the brake below: the panda latches the pedal on every pressed frame
      ret.gasPressed = ret.gasPressed or any(v > 0 for v in cp.vl_all["GAS_PEDAL"]["GAS_PEDAL_USER"])
    else:
      ret.gasPressed = cp.vl["CAR_OVERALL_SIGNALS2"]["GAS_POSITION"] > 0
    ret.brakePressed = cp.vl["BRAKE2"]["PEDAL_BRAKE_PRESSED"] != 0
    if self.CP.carFingerprint == CAR.GWM_HAVAL_H6_MK4:
      # any brake frame of the step: a press and release drained together still ends ACC in selfdrived, as the panda
      # ended it on that frame (it keeps ACC blocked until the next detent)
      ret.brakePressed = ret.brakePressed or any(cp.vl_all["BRAKE2"]["PEDAL_BRAKE_PRESSED"])

    if self.CP.carFingerprint == CAR.GWM_HAVAL_H6_MK4:
      drive_mode = int(cp.vl["DRIVE_GEAR"]["DRIVE_MODE_GEAR_REAL"])
    else:
      drive_mode = int(cp.vl["CAR_OVERALL_SIGNALS"]["DRIVE_MODE"])

    ret.parkingBrake = drive_mode == 0
    ret.gearShifter = GearShifter.drive if drive_mode == 1 else \
                      GearShifter.neutral if drive_mode == 2 else \
                      GearShifter.reverse if drive_mode == 3 else \
                      GearShifter.park

    # STEERING_ANGLE is an unsigned magnitude; STEERING_DIRECTION / RATE_DIRECTION give the side.
    # openpilot convention: steeringAngleDeg POSITIVE = LEFT turn. Both platforms use the same encoding.
    # MK4 sign corrected 2026-06-22: the previous `(1 if DIRECTION else -1)` form was INVERTED — it read
    # POSITIVE on RIGHT turns (proven via GPS heading, corr +0.82). openpilot's canonical steering angle is
    # OPPOSITE-signed to desiredCurvature (the shared-code command negates it and the wheel tracks that); a
    # flipped readback fed paramsd a sign-wrong angle↔yaw relationship and rendered the UI wheel backwards.
    # Tesla negates its raw SAS for the same reason.
    stalk = cp.vl["STEER_AND_AP_STALK"]
    ret.steeringAngleDeg = stalk["STEERING_ANGLE"] * (-1 if stalk["STEERING_DIRECTION"] else 1)
    ret.steeringRateDeg = stalk["STEERING_RATE"] * (-1 if stalk["RATE_DIRECTION"] > 0 else 1)

    if self.CP.carFingerprint == CAR.GWM_HAVAL_H6_MK4:
      # EPS_FAULT_PERMANENT (bit125) cycles 0/1 during normal MK4 operation → spurious
      # steerTempUnavailable. Real safety is the panda driver; disable counter-based detection.
      ret.steerFaultTemporary = False
    else:
      self.steer_fault_temporary_counter = (self.steer_fault_temporary_counter + 1) if (cp.vl["RX_STEER_RELATED"]["EPS_FAULT_PERMANENT"] == 1) else 0
      ret.steerFaultTemporary = self.steer_fault_temporary_counter > 100
    ret.steerFaultPermanent = False

    # before steeringPressed: the lane change nudge threshold depends on the blinker
    ret.leftBlinker, ret.rightBlinker = self.update_blinker_from_lamp(50, cp.vl["LIGHTS"]["LEFT_TURN_SIGNAL"],
                                                                      cp.vl["LIGHTS"]["RIGHT_TURN_SIGNAL"])
    ret.steeringTorque = cp.vl["RX_STEER_RELATED"]["B_RX_DRIVER_TORQUE"]
    if self.CP.carFingerprint == CAR.GWM_HAVAL_H6_MK4:
      # B_RX_EPS_TORQUE bytes are static on MK4 (always reads 0); use driver torque as proxy
      ret.steeringTorqueEps = ret.steeringTorque
    else:
      ret.steeringTorqueEps = cp.vl["RX_STEER_RELATED"]["B_RX_EPS_TORQUE"]
    # Two independent lateral gates on MK4 (do not conflate):
    # (1) steeringPressed (here): shared car_specific EventName.steerOverride / OVERRIDE_LATERAL.
    #     Hysteresis ON 155 / OFF 120 — was 140/100; hands-off peaks still hit ~140 (routes 70/72/73)
    #     and kept firing steerOverride. MK3 stays a flat 50.
    # (2) carcontroller OVERRIDE_TORQUE (130) + debounce: drops lat_active on a sustained grab for the
    #     angle command path. Tuned for fully hands-off driving (clean takeovers), not "rest a hand".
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
      # Every frame of this cycle, not only the last: a light UP lives only on 20 Hz 0xC7, and a card step that
      # drains two frames must not lose the one carrying it (off is UP only).
      stalk_up = bool(cp.vl["GEAR_STALK"]["STALK_UP"]) or any(cp.vl_all["GEAR_STALK"]["STALK_UP"])
      cancel = mk4_stalk_cancel(cancel or any(cp.vl_all["STEER_AND_AP_STALK"]["AP_CANCEL_COMMAND"]), stalk_up)
      # MK4 does not use main_on (cruiseState.available follows the gear below); brake already ends ACC in
      # selfdrived (MADS) without clearing available, which flooded wrongCarMode on route 00000016.
    elif cancel or ret.brakePressed:
      self.main_on = False

    if self.CP.carFingerprint == CAR.GWM_HAVAL_H6_MK4:
      # MK4 runs its OWN cruise loop (pcmCruise=False): engagement + set-speed + personality come from
      # the wheel/stalk buttons, NOT the OEM ACC (which freezes its set speed once openpilot owns the car).
      # The stalk's two DOWN gestures (msg 0xC7 GEAR_STALK) map onto two modes:
      #   gentle DOWN released short of the detent, or a detent with the brake down -> ButtonType.lkas, lateral only
      #   FURTHER_DOWN detent, brake up                                             -> ButtonType.setCruise, lateral + ACC
      # The panda arms controls_allowed on any STALK_DOWN (gwm.h, GwmSafetyFlags.OP_CRUISE).
      # DOWN is the same physical motion as shifting N→D / R→D, so gate engagement to when the gear
      # is already D (this frame and last) and the car is moving — a gear shift must not auto-engage.
      # every gear frame of this step and the last: N and back to D drained in one step is still a shift
      gear_all_d = drive_mode == 1 and all(g == 1 for g in cp.vl_all["DRIVE_GEAR"]["DRIVE_MODE_GEAR_REAL"])
      gear_d = gear_all_d and self.prev_gear_all_d
      # moving: every front-wheel sample of this step and the last one of the step before, above 0.5 m/s. The front
      # wheels only: their block's CRC is the one the panda (and the CANParser) checks, the rear block's is not
      speeds = cp.vl_all["WHEEL_SPEEDS"]
      front_kph = min(cp.vl["WHEEL_SPEEDS"]["FRONT_LEFT_WHEEL_SPEED"], cp.vl["WHEEL_SPEEDS"]["FRONT_RIGHT_WHEEL_SPEED"])
      front_min_kph = min([*speeds["FRONT_LEFT_WHEEL_SPEED"], *speeds["FRONT_RIGHT_WHEEL_SPEED"], front_kph, self.prev_front_kph])
      # The step's DOWN gestures, judged fail-closed so that openpilot stays narrower than the panda (see mk4_stalk):
      # the last one of the step decides, as a fresh press.
      stalk = cp.vl_all["GEAR_STALK"]
      event = self.stalk_gestures.update(zip(stalk["STALK_DOWN"], stalk["STALK_FURTHER"], stalk["STALK_UP"], strict=True),
                                         brake=ret.brakePressed, brake_last=bool(cp.vl["BRAKE2"]["PEDAL_BRAKE_PRESSED"]),
                                         cancel=cancel, gear_d=gear_d, moving=front_min_kph * CV.KPH_TO_MS > 0.5,
                                         counters_ok=all(cp.message_states[a].counter_fail == 0 for a in GWM_RX_COUNTER))
      gesture = {"acc": ButtonType.setCruise, "lat": ButtonType.lkas}[event] if event is not None else None

      # Wheel scroll = set-speed +/-. Each momentary click is stretched into a synthetic long-press so
      # VCruiseHelper steps +/-5 km/h (see MK4_SCROLL_HOLD); a click while still held adds another cycle so
      # rapid clicks accumulate (a pulse right after another is the same click, see MK4_SCROLL_DEBOUNCE). The
      # latched speed_up/speed_down (not the raw click) are what we emit. The first press still initializes the set
      # speed from vEgo without stepping. Wheel follow-distance buttons move the camera's dash; the personality
      # follows it (interface.py). Stalk UP / lateral button cancels.
      # a click is one 0x254 frame: when card drains [1, 0] in one step vl reads 0, so look at every frame (as GEAR_STALK)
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
        *([structs.CarState.ButtonEvent(pressed=True, type=gesture), structs.CarState.ButtonEvent(pressed=False, type=gesture)]
          if gesture is not None else []),
        *create_button_events(speed_up, self.prev_speed_up, {1: ButtonType.accelCruise}),
        *create_button_events(speed_down, self.prev_speed_down, {1: ButtonType.decelCruise}),
        *create_button_events(int(cancel), self.prev_cancel, {1: ButtonType.cancel}),
      ]
      self.prev_speed_up, self.prev_speed_down = speed_up, speed_down
      self.prev_cancel = int(cancel)
      self.prev_gear_all_d = gear_all_d
      self.prev_front_kph = front_kph

      # Available whenever in Drive and ACC not faulted — not only after stalk arm. Coupling available
      # to main_on made wrongCarMode fire for entire segments until the next engage (route 00000016:
      # ~11k wrongCarMode). The stalk is still required for enable.
      ret.cruiseState.available = bool(drive_mode == 1) and not ret.accFaulted
      # pcmCruise=False: selfdrived owns cruiseState.enabled — don't set it here.
    else:
      # MK3 (unchanged): pcmCruise=True, engage latch off the AP_ENABLE stalk gesture's falling edge.
      self.is_activation_lever_pulled = bool(cp.vl["STEER_AND_AP_STALK"]["AP_ENABLE_COMMAND"])
      if not self.is_activation_lever_pulled and self.prev_activation_lever_pulled and not self.main_on:
        self.main_on = True
      self.prev_activation_lever_pulled = self.is_activation_lever_pulled
      ret.cruiseState.available = self.main_on
      ret.cruiseState.enabled = self.main_on

    return ret

  def update_button_enable(self, buttonEvents):
    if not self.CP.pcmCruise:
      for b in buttonEvents:
        # Detent press (setCruise) engages ACC. Wheel +/- only changes set-speed.
        # Gentle DOWN is ButtonType.lkas — not here.
        if b.type == ButtonType.setCruise and b.pressed:
          return True
    return False

  @staticmethod
  def get_can_parsers(CP):
    return {
      Bus.main: CANParser(DBC[CP.carFingerprint][Bus.pt], [], 0),
      Bus.cam: CANParser(DBC[CP.carFingerprint][Bus.pt], [], 2),
    }
