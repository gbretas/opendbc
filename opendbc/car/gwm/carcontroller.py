import numpy as np
from opendbc.can.packer import CANPacker
from opendbc.car import Bus, DT_CTRL, structs
from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.lateral import apply_meas_steer_torque_limits, apply_steer_angle_limits_vm
from opendbc.car.interfaces import CarControllerBase
from opendbc.car.vehicle_model import VehicleModel
from opendbc.car.gwm import gwmcan
from opendbc.car.gwm.carstate import MK4_LANE_CHANGE_MIN_SPEED
from opendbc.car.gwm.mk4_lat_latch import MK4_LAT_ACTIVE_HAND_TORQUE, Mk4LatLatch
from opendbc.car.gwm.mk4_rearm import Mk4EpsRearm
from opendbc.car.gwm.values import CarControllerParams, CAR

SteerControlType = structs.CarParams.SteerControlType

LongCtrlState = structs.CarControl.Actuators.LongControlState

MAX_USER_TORQUE = 100  # 1.0 Nm

# MK4: driver torque sent to the camera (0x147) while engaged. Below ~102 it takes the hands as off the wheel: it warns, then
# makes the EPS give up. openpilot's driver monitoring replaces it. Grows with the commanded angle, as on the MK3, and stays
# below a hard grab, which passes through.
MK4_HANDS_ON_TORQUE = 120
MK4_HANDS_ON_TORQUE_MAX = 170
MK4_HANDS_ON_ANGLE_GAIN = 8  # per deg

# controlsd drops latActive below 0.3 m/s: the lane keeping icon stays on through a stop
MK4_HUD_STANDSTILL_SPEED = 0.5  # m/s
MK4_ACC_ON = (3, 5)  # the camera's CRUISE_STATE_2: active, driver on the gas
# The camera's set speed moves to the next multiple of 5 kph per click of the wheel. When openpilot raises its own on a gas
# release, clicks are sent to the camera until it catches up.
MK4_SPEED_SYNC_STEP = 5  # kph
MK4_SPEED_SYNC_GAP_FRAMES = 40  # between clicks, for the camera's 10 Hz ACC message to show each
MK4_SPEED_SYNC_MAX_CLICKS = 25  # per target set speed
MK4_SPEED_SYNC_GAS_FRAMES = 20  # a raise comes 1-3 frames after the pedal is released
MK4_ANGLE_LPF_DT = 0.02  # s


def mk4_angle_lpf(prev: float, target: float, v_kph: float) -> float:
  """One step of the low-pass on the requested angle"""
  tau = float(np.interp(v_kph, CarControllerParams.MK4_ANGLE_LPF_V, CarControllerParams.MK4_ANGLE_LPF_TAU))
  return prev + MK4_ANGLE_LPF_DT / (tau + MK4_ANGLE_LPF_DT) * (target - prev)


# MK4: BRAKE_GAS_STATE, which lets the e-motor regenerate, has a hysteresis against planner noise around 0 m/s^2.
# BRAKE_OR_GAS_REQ and the commands follow the accel every frame: holding a brake request with the brake released faults the
# stock ACC.
MK4_REGEN_ON_MS2 = -0.08
MK4_REGEN_OFF_MS2 = 0.05

# MK4: the switch from gas to brake waits for a real decel request, as each one jolts the car by 0.2-0.3 m/s^2 and planner
# noise made several per second at a constant speed. Back to gas at 0 m/s^2. In between it is a gas request at MK4_GAS_COAST.
MK4_BRAKE_ON_MS2 = MK4_REGEN_ON_MS2
MK4_BRAKE_HYST_MIN_SPEED = 5.0  # m/s, below it and while stopping the sign of the accel decides


class CarController(CarControllerBase):
  def __init__(self, dbc_names, CP):
    super().__init__(dbc_names, CP)
    self.params = CarControllerParams(self.CP)
    self.packer = CANPacker(dbc_names[Bus.main])
    self.apply_torque_last = 0
    self.apply_angle_last = 0.0
    self.angle_lpf = 0.0
    self.CAN = gwmcan.CanBus(CP)
    self.accel = 0.0
    self.is_mk4 = CP.carFingerprint == CAR.GWM_HAVAL_H6_MK4
    self.VM = VehicleModel(CP)

    # the rest is MK4 only
    # steering
    self.lat_latch = Mk4LatLatch()  # leaves the wheel to the driver
    self.eps_rearm = Mk4EpsRearm()  # drops the request for a moment when the EPS stops following it
    self.lat_active_out = False     # after the latch, not the re-arm: interface.py counts EPS faults while it is on
    self.steer_cfg = gwmcan.MK4_STEER_CFG_ZERO
    self.steer_cmd_active_last = False
    self.driver_ended = False       # brake or stalk UP since openpilot engaged
    self.driver_ended_long = False  # gentle stalk DOWN since the ACC engaged: only steering is left

    # longitudinal
    self.regen_brake = False        # MK4_REGEN_*
    self.brake_mode = False         # MK4_BRAKE_*
    self.speed_real = 0             # the camera's last nonzero SPEED_REAL
    self.hold_brake = 0.            # standstill hold, brake counts (0 while not holding)
    self.start_request_frames = 0   # openpilot has asked to pull away for this long
    self.start_frames = 0           # left with the pull-away gas on

    # cluster
    self.hud_steer = False
    self.cancel_stock_acc = False   # openpilot disengaged and the camera's ACC is still on
    self.camera_holds = False       # the camera's ACC holds the car at a standstill: its CRUISE_STATE_2 is mostly "available" then
    self.enabled_prev = False
    self.long_active_prev = False
    self.cancel_demote_frames = 0   # left showing "available" instead of the camera's "inactive"
    self.lkas_standby_frames = 0    # left showing LKAS_STATE 1 instead of the camera's 0
    self.exit_chime_frames = 0      # left hiding the camera's ACC_EXITED
    self.exit_flag_seen = False
    self.acc_gas_override = False   # driver on the gas with the ACC engaged

    # set speed clicks
    self.speed_sync_wait = 0        # until the next click may go out
    self.speed_sync_clicks = 0      # sent for this set speed
    self.speed_sync_armed = False   # openpilot's set speed rose and the camera's has not caught up
    self.speed_sync_last_op: int | None = None
    self.speed_sync_gas_recent = 0  # left in which a raise counts as the gas pedal's

  def update_quiet_cancel(self, CC, gas_pressed: bool, camera_deactivated: bool = False, camera_exit_flag: bool = False):
    # The cluster chimes when the camera's ACC goes from on (0x1a) to deactivated (0x0a) and sounds a take-over alarm when it
    # sees 0x0a right after a session: show "available" (0x12) instead when the ACC ends. The gas override is silent and
    # follows the camera.
    if CC.longActive:
      self.cancel_demote_frames = 0
    elif (self.enabled_prev and not CC.enabled) or (self.long_active_prev and not gas_pressed):
      self.cancel_demote_frames = 200  # 2 s
    elif camera_deactivated and (CC.enabled or self.cancel_demote_frames > 0):
      # the camera stays deactivated for as long as the brake is down: hold until it leaves by itself
      self.cancel_demote_frames = max(self.cancel_demote_frames - 1, 1)
    else:
      self.cancel_demote_frames = max(0, self.cancel_demote_frames - 1)
    # LKAS_STATE 5 -> 0 sets off the same alarm, 5 -> 1 does not. 1 is drawn as a red lane keeping icon, so not for long.
    if CC.enabled:
      self.lkas_standby_frames = 0
    elif self.enabled_prev:
      self.lkas_standby_frames = 200  # 2 s
    else:
      self.lkas_standby_frames = max(0, self.lkas_standby_frames - 1)
    # The camera sets ACC_EXITED on every exit until after the brake is released, and the cluster double-beeps on it. The
    # exit was the driver's own, and openpilot alerts on its own: hide it until the camera clears it.
    if CC.longActive:
      self.exit_chime_frames = 0
    elif (self.enabled_prev and not CC.enabled) or (self.long_active_prev and not gas_pressed):
      self.exit_chime_frames = 3000  # at most 30 s
      self.exit_flag_seen = camera_exit_flag
    elif self.exit_chime_frames > 0:
      if camera_exit_flag:
        self.exit_flag_seen = True
      self.exit_chime_frames = 0 if (self.exit_flag_seen and not camera_exit_flag) else self.exit_chime_frames - 1
    # longActive drops while the driver is on the gas, but the ACC stays engaged: keep the ICC icon and the set speed
    if not CC.enabled or not gas_pressed:
      self.acc_gas_override = False
    elif CC.longActive or self.long_active_prev or not self.enabled_prev:
      # also when engaged with the pedal already down
      self.acc_gas_override = True
    self.enabled_prev = CC.enabled
    self.long_active_prev = CC.longActive

  @staticmethod
  def set_speed_kph(CC) -> int | None:
    """openpilot's set speed as the cluster draws it, None while there is none."""
    kph = int(round(float(CC.hudControl.setSpeed) * CV.MS_TO_KPH)) if CC.hudControl.speedVisible else 0
    return kph if 0 < kph < 200 else None

  def acc_cluster_args(self, CC) -> dict:
    """Arguments for create_acc_cluster_mk4: ICC with openpilot's set speed while ACC is engaged, gas override included;
    otherwise the ICC icon hidden and the quiet-cancel masks."""
    return dict(
      active=bool(CC.longActive or self.acc_gas_override),
      cancel_demote=self.cancel_demote_frames > 0,
      hide_exit_chime=self.exit_chime_frames > 0,
      set_speed_kph=self.set_speed_kph(CC),
    )

  # why steering is held off, for the UI
  @property
  def override_active(self) -> bool:
    return self.lat_latch.override_active

  @property
  def return_wait(self) -> bool:
    return self.lat_latch.return_wait

  @staticmethod
  def lane_change_dir(CC, CS) -> int:
    """+1 / -1 while a lane change is on toward the driver's blinker, with that blind spot clear, else 0 (MK4_LAT_LC_GRAB).
    controlsd sets CC.leftBlinker and CC.rightBlinker for every lane change state but off."""
    if CS.out.vEgo < MK4_LANE_CHANGE_MIN_SPEED:  # same speed DesireHelper uses
      return 0
    if CS.out.leftBlinker and not CS.out.rightBlinker and CC.leftBlinker and not CS.out.leftBlindspot:
      return 1
    if CS.out.rightBlinker and not CS.out.leftBlinker and CC.rightBlinker and not CS.out.rightBlindspot:
      return -1
    return 0

  def angle_command(self, target_angle: float, CS, lat_active: bool) -> float:
    """Low-pass, clamp around the measured wheel, then the rate limits. The clamp comes first: after them, a fast wheel would move
    the command by more in a frame than the panda allows. The low-pass restarts from the final command, so that it does not
    keep integrating a target the clamp holds off."""
    if self.is_mk4:
      # start from the wheel on every engage
      self.angle_lpf = (mk4_angle_lpf(self.angle_lpf, target_angle, float(CS.out.vEgoRaw) * CV.MS_TO_KPH)
                        if lat_active else float(CS.out.steeringAngleDeg))
      target_angle = self.angle_lpf
    # no windup past a wheel that is not following, less so when the EPS says that it is not obeying
    if self.is_mk4 and lat_active:
      eps_obeying = int(CS.eps_stock_values.get("A_RX_STEER_REQUESTED", 1)) == 1
      err_max = (CarControllerParams.MK4_ANGLE_ERROR_MAX if eps_obeying
                 else CarControllerParams.MK4_ANGLE_ERROR_MAX_NOT_OBEYING)
      target_angle = float(np.clip(target_angle,
                                   CS.out.steeringAngleDeg - err_max,
                                   CS.out.steeringAngleDeg + err_max))
    apply_angle = apply_steer_angle_limits_vm(target_angle, self.apply_angle_last,
                                              CS.out.vEgoRaw, CS.out.steeringAngleDeg, lat_active,
                                              CarControllerParams, self.VM)
    # a lower rate at low speed, where the vehicle model's limits are wide and the wheel hunts
    if self.is_mk4 and lat_active:
      v_kph = float(CS.out.vEgoRaw) * CV.MS_TO_KPH
      max_rate = float(np.interp(
        v_kph,
        [CarControllerParams.MK4_ANGLE_RATE_V_LO, CarControllerParams.MK4_ANGLE_RATE_V_HI],
        [CarControllerParams.MK4_ANGLE_RATE_LOW, CarControllerParams.MK4_ANGLE_RATE_HIGH],
      ))
      apply_angle = float(np.clip(apply_angle,
                                  self.apply_angle_last - max_rate,
                                  self.apply_angle_last + max_rate))
    if self.is_mk4 and lat_active:
      self.angle_lpf = apply_angle
    return apply_angle

  def rearm_eps(self, CC, CS, lat_active: bool) -> bool:
    """lat_active, or False while the re-arm holds the request off."""
    # CC.latActive is a few frames late on the brake and on a stalk UP
    driver_active = abs(CS.out.steeringTorque) > MK4_LAT_ACTIVE_HAND_TORQUE or CS.out.brakePressed or bool(CS.prev_cancel)
    return self.eps_rearm.update(CC.latActive, lat_active, int(CS.eps_stock_values["A_RX_STEER_REQUESTED"]) == 1, driver_active)

  def update_steer_cfg(self, lat_active: bool, eps_obeying: bool) -> None:
    """Ramp of the authority byte, as the camera does: MK4_STEER_CFG_ZERO until the EPS obeys, then up to MK4_STEER_CFG_FULL. Once
    started it goes on through a dip of A_RX."""
    if not lat_active or not self.steer_cmd_active_last:
      self.steer_cfg = gwmcan.MK4_STEER_CFG_ZERO
    elif eps_obeying or self.steer_cfg > gwmcan.MK4_STEER_CFG_ZERO:
      self.steer_cfg = min(gwmcan.MK4_STEER_CFG_FULL, self.steer_cfg + gwmcan.MK4_STEER_CFG_RAMP_STEP)
    self.steer_cmd_active_last = lat_active

  def speed_sync_click(self, CC, acc_stock_raw: bytes, gas_pressed: bool) -> bool:
    """True when an UP click should go to the camera, whose set speed the cluster shows, for it to catch up with openpilot's after
    a raise with the gas pedal. The driver's own clicks move the camera before openpilot, and must not be undone."""
    op_kph = self.set_speed_kph(CC)
    cam_next = (acc_stock_raw[22] // MK4_SPEED_SYNC_STEP + 1) * MK4_SPEED_SYNC_STEP
    self.speed_sync_gas_recent = MK4_SPEED_SYNC_GAS_FRAMES if gas_pressed else max(0, self.speed_sync_gas_recent - 1)
    if op_kph is not None:
      if self.speed_sync_last_op is not None and op_kph != self.speed_sync_last_op:
        # only a raise right after the gas pedal starts it, any other step while it runs keeps it going
        rose_on_gas = op_kph > self.speed_sync_last_op and self.speed_sync_gas_recent > 0
        self.speed_sync_armed = cam_next <= op_kph and (rose_on_gas or self.speed_sync_armed)
        self.speed_sync_clicks = 0
        self.speed_sync_wait = MK4_SPEED_SYNC_GAP_FRAMES  # let the camera settle first
      self.speed_sync_last_op = op_kph
    else:
      self.speed_sync_last_op = None  # disengaged: the next engage is not a raise
    # end it when the ACC does. longActive takes a few frames to come back after the gas pedal is released.
    if not (CC.longActive or gas_pressed or self.speed_sync_gas_recent > 0):
      self.speed_sync_armed = False
    if self.speed_sync_wait > 0:
      self.speed_sync_wait -= 1
      return False
    cam_active = ((acc_stock_raw[18] >> 3) & 0x7) == 3
    if not (self.speed_sync_armed and op_kph is not None and CC.longActive and cam_active and not gas_pressed):
      return False
    if cam_next > op_kph or self.speed_sync_clicks >= MK4_SPEED_SYNC_MAX_CLICKS:
      self.speed_sync_armed = False
      return False
    self.speed_sync_clicks += 1
    self.speed_sync_wait = MK4_SPEED_SYNC_GAP_FRAMES
    return True

  def long_braking(self, accel: float, long_active: bool, stopping: bool, v_ego: float) -> bool:
    """True for a brake request, False for a gas request (MK4_BRAKE_*)"""
    braking = accel < 0
    if long_active and not stopping and v_ego > MK4_BRAKE_HYST_MIN_SPEED and not self.brake_mode:
      braking = accel <= MK4_BRAKE_ON_MS2
    self.brake_mode = braking and long_active
    return braking

  def update_start(self, actuators, long_active: bool, v_ego_raw: float) -> None:
    """MK4 pull-away (CarControllerParams.MK4_START_*), every control step. While stopping, accel is longcontrol's own ramp
    down to stopAccel: only below that is it a brake request."""
    P = CarControllerParams
    pid = actuators.longControlState == LongCtrlState.pid
    brake_request = actuators.accel < (P.MK4_START_CANCEL_ACCEL if pid else self.CP.stopAccel - 0.1)
    if not long_active or brake_request or v_ego_raw >= P.MK4_START_MOVING_SPEED:
      self.start_request_frames = self.start_frames = 0
      return
    self.start_request_frames = self.start_request_frames + 1 if pid and actuators.accel > P.MK4_START_MIN_ACCEL else 0
    if self.start_request_frames == P.MK4_START_CONFIRM_FRAMES and self.start_frames == 0:
      self.start_frames = P.MK4_START_FRAMES
    else:
      self.start_frames = max(0, self.start_frames - 1)

  def update_hold(self, actuators, long_active: bool, v_ego: float) -> None:
    """MK4 standstill hold (CarControllerParams.MK4_HOLD_*), every control step: from the brake already asked for up to the
    stock hold, never below 1 count (a brake request with the brake released faults the stock ACC)."""
    P = CarControllerParams
    stopping = actuators.longControlState == LongCtrlState.stopping and self.start_frames == 0
    if long_active and stopping and v_ego < P.MK4_HOLD_SPEED:
      requested = actuators.accel / P.ACCEL_MIN * (gwmcan.BRAKE_MAX - gwmcan.BRAKE_RELEASED)
      self.hold_brake = min(P.MK4_HOLD_BRAKE, max(1., requested, self.hold_brake + P.MK4_HOLD_BRAKE_RATE * DT_CTRL))
    else:
      self.hold_brake = 0.

  def hud_steer_required(self, CC, CS) -> bool:
    # latActive drops at standstill while openpilot stays engaged
    stopped = self.is_mk4 and CC.enabled and CS.out.vEgo < MK4_HUD_STANDSTILL_SPEED
    self.hud_steer = CC.latActive or (self.hud_steer and stopped)
    return self.hud_steer

  def update(self, CC, CS, now_nanos):
    can_sends = []
    actuators = CC.actuators
    if self.is_mk4:
      # the panda ends controls on the frame the driver brakes or taps UP; openpilot disengages a step or two later
      self.driver_ended = CC.enabled and (self.driver_ended or CS.out.brakePressed or bool(CS.prev_cancel))
      self.driver_ended_long = CC.longActive and (self.driver_ended_long or CS.gentle_pull)
      lat_active = self.lat_latch.update(CC.latActive and not self.driver_ended, CS.out.steeringTorque, CS.out.steeringAngleDeg,
                                         actuators.steeringAngleDeg, CS.out.vEgoRaw * CV.MS_TO_KPH, self.lane_change_dir(CC, CS))

      # The same pull engages the camera's ACC, but a light stalk UP ends only openpilot: end both, or the camera would drive on
      # by itself without openpilot longitudinal, and with it as soon as the comma is off.
      acc_state = 0 if CS.acc_stock_raw is None else (CS.acc_stock_raw[18] >> 3) & 0x7
      if CS.acc_cmd_stock_raws:
        self.camera_holds = CS.acc_cmd_stock_raws[-1][9] & 0x1F == gwmcan.REQ_HOLD
      stock_acc_on = acc_state in MK4_ACC_ON or self.camera_holds
      self.cancel_stock_acc = stock_acc_on and not CC.enabled and (self.enabled_prev or self.cancel_stock_acc)

      camera_deactivated = acc_state == 1
      camera_exit_flag = CS.acc_stock_raw is not None and bool(CS.acc_stock_raw[17] & 0x04)
      self.update_quiet_cancel(CC, CS.out.gasPressed, camera_deactivated, camera_exit_flag)
    else:
      lat_active = CC.latActive and abs(CS.out.steeringTorque) < MAX_USER_TORQUE
    self.lat_active_out = lat_active
    if self.is_mk4:
      lat_active = self.rearm_eps(CC, CS, lat_active)

    if CC.cruiseControl.cancel or self.cancel_stock_acc:
      can_sends.append(gwmcan.create_cancel_command(self.packer, self.CAN, CS.steer_and_ap_stalk_msg))

    if self.CP.steerControlType == SteerControlType.angle:
      # MK4: one STEER_CMD out per camera STEER_CMD in. The counter follows the camera's, and the EPS drops the request when
      # it repeats or jumps; the camera's 50 Hz drifts against this 100 Hz loop, so a send on every second loop did both in bursts.
      if CS.steer_cmd_stock_raws:
        # the controller's wheel angle straight through, then lateral jerk + accel limits via the vehicle model. The helper
        # holds the current wheel angle when not lat_active, giving a bumpless hand-back on driver override.
        apply_angle = self.angle_command(actuators.steeringAngleDeg, CS, lat_active)
        for stock_raw in CS.steer_cmd_stock_raws:
          self.update_steer_cfg(lat_active, int(CS.eps_stock_values["A_RX_STEER_REQUESTED"]) == 1)
          can_sends.append(gwmcan.create_steer_command_angle(self.CAN, stock_raw, apply_angle, lat_active, self.steer_cfg))
        self.apply_angle_last = apply_angle

      # The panda does not forward the EPS message (0x147) to the camera: send every frame, engaged or not. Engaged, with
      # the driver torque of hands on the wheel (MK4_HANDS_ON_*), or the driver's own when it is higher.
      for stock_raw in CS.eps_stock_raws:
        spoof_torque = int(CS.out.steeringTorque)
        if CC.enabled:
          mag = min(MK4_HANDS_ON_TORQUE_MAX, MK4_HANDS_ON_TORQUE + MK4_HANDS_ON_ANGLE_GAIN * abs(self.apply_angle_last))
          if abs(spoof_torque) <= mag:
            spoof_torque = int(mag if self.apply_angle_last >= 0 else -mag)
        can_sends.append(gwmcan.create_wheel_touch_mk4(self.CAN, stock_raw, spoof_torque))
    elif self.frame % 2 == 0:  # 50 Hz
      new_torque = int(round(actuators.torque * self.params.STEER_MAX))
      apply_torque = apply_meas_steer_torque_limits(new_torque, self.apply_torque_last, CS.out.steeringTorqueEps, self.params)
      # Prevent sending the same 'apply_torque = 1' torque repeatedly, as it can cause EPS faults.
      if abs(apply_torque) == 1:
        apply_torque = apply_torque * 2
      if not lat_active:
        apply_torque = 0
      can_sends.append(gwmcan.create_steer_command(
        self.packer,
        self.CAN,
        camera_stock_values=CS.camera_stock_values,
        steer=apply_torque,
        steer_req=lat_active,
      ))
      self.apply_torque_last = apply_torque

      ea_simulated_torque = float(np.clip(apply_torque * 2, -self.params.STEER_MAX, self.params.STEER_MAX))
      if abs(CS.out.steeringTorque) > abs(ea_simulated_torque):
        ea_simulated_torque = CS.out.steeringTorque
      can_sends.append(gwmcan.create_wheel_touch(
        self.packer,
        self.CAN,
        eps_stock_values=CS.eps_stock_values,
        ea_simulated_torque=ea_simulated_torque,
      ))

    long_active = CC.longActive
    if self.is_mk4:
      long_active = bool(long_active and not (self.driver_ended or self.driver_ended_long or CS.out.gasPressed))
      self.update_start(actuators, long_active, CS.out.vEgoRaw)
      self.update_hold(actuators, long_active, CS.out.vEgo)

    # Longitudinal control: 50 Hz, on the MK4 one ACC_CMD out per camera ACC_CMD in (freshness value and MAC, as STEER_CMD)
    if self.CP.openpilotLongitudinalControl and (CS.acc_cmd_stock_raws if self.is_mk4 else self.frame % 2 == 0):
      standstill = actuators.longControlState == LongCtrlState.stopping
      self.accel = float(np.clip(actuators.accel, CarControllerParams.ACCEL_MIN, CarControllerParams.ACCEL_MAX))
      hold = self.hold_brake > 0
      if hold:
        self.accel = CarControllerParams.ACCEL_MIN * self.hold_brake / (gwmcan.BRAKE_MAX - gwmcan.BRAKE_RELEASED)
      elif self.start_frames > 0:
        self.accel = max(self.accel, CarControllerParams.MK4_START_ACCEL)
      if self.accel < 0:
        accel = - abs(self.accel / CarControllerParams.ACCEL_MIN)
      else:
        accel = self.accel / CarControllerParams.ACCEL_MAX
      if self.is_mk4:
        # braking (BRAKE_OR_GAS_REQ / cmds): sign of accel with the anti-dither entry threshold.
        # regen_brake (BRAKE_GAS_STATE only): light hysteresis — see MK4_REGEN_* above.
        braking = self.long_braking(self.accel, long_active, standstill, CS.out.vEgo)
        if not long_active:
          self.regen_brake = False
        elif hold or self.accel <= MK4_REGEN_ON_MS2:
          self.regen_brake = True
        elif self.accel >= MK4_REGEN_OFF_MS2:
          self.regen_brake = False
        for stock_raw in CS.acc_cmd_stock_raws:
          self.speed_real = stock_raw[14] or self.speed_real
          can_sends.append(gwmcan.create_longitudinal_command_mk4(self.CAN, stock_raw, accel, long_active, standstill,
                                                                  self.regen_brake, braking, speed_real=self.speed_real, hold=hold))
      else:
        can_sends.append(gwmcan.create_longitudinal_command(self.packer, self.CAN, CS.longitudinal_stock_values, accel, CC.longActive, standstill))

    # HUD updates, 20 Hz
    if self.is_mk4:
      # the camera's own hands-on monitor keeps running and warns while openpilot steers; driver monitoring replaces it
      can_sends += [gwmcan.create_hud_command_mk4(self.CAN, stock_raw, self.hud_steer_required(CC, CS), self.lkas_standby_frames > 0,
                                                  hide_hands_off=CC.enabled) for stock_raw in CS.hud_stock_raws]
    elif self.frame % 5 == 0:
      can_sends.append(gwmcan.create_hud_command(self.packer, self.CAN, CS.hud_stock_values, self.hud_steer_required(CC, CS)))

    # MK4: the camera's ACC (0x2AB, 10 Hz) onto main, which the panda blocks (relay slot): with openpilot's set
    # speed while ACC is engaged, masked otherwise (create_acc_cluster_mk4). The camera's own set speed is clicked up to
    # openpilot's (speed_sync_click), so that most frames go out untouched.
    if self.is_mk4 and self.CP.openpilotLongitudinalControl:
      can_sends += [gwmcan.create_acc_cluster_mk4(self.CAN, stock_raw, **self.acc_cluster_args(CC)) for stock_raw in CS.acc_stock_raws]
      if CS.acc_stock_raw is not None and self.speed_sync_click(CC, CS.acc_stock_raw, CS.out.gasPressed):
        can_sends.append(gwmcan.create_speed_up_click_mk4(self.CAN))

    new_actuators = actuators.as_builder()
    if self.CP.steerControlType == SteerControlType.angle:
      new_actuators.steeringAngleDeg = self.apply_angle_last
    else:
      new_actuators.torque = self.apply_torque_last / self.params.STEER_MAX
      new_actuators.torqueOutputCan = self.apply_torque_last
    new_actuators.accel = self.accel

    self.frame += 1
    return new_actuators, can_sends
