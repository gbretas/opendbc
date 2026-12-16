import numpy as np
from opendbc.can.packer import CANPacker
from opendbc.car import Bus, structs
from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.lateral import apply_meas_steer_torque_limits, apply_steer_angle_limits_vm
from opendbc.car.interfaces import CarControllerBase
from opendbc.car.vehicle_model import VehicleModel
from opendbc.car.gwm import gwmcan
from opendbc.car.gwm.carstate import MK4_LANE_CHANGE_MIN_SPEED
from opendbc.car.gwm.mk4_lat_latch import Mk4LatLatch
from opendbc.car.gwm.values import CarControllerParams, CAR

SteerControlType = structs.CarParams.SteerControlType

LongCtrlState = structs.CarControl.Actuators.LongControlState

MAX_USER_TORQUE = 100  # 1.0 Nm

# MK4 hands-on keepalive: driver torque we spoof to the camera/ADAS (via 0x147 on the camera bus) so it never
# runs its hands-off "hold the wheel" warning + safe-stop escalation and the EPS keeps steering hands-off.
# comma's DM camera is the attention monitor. The MK3 torque path does this dynamically (ea_simulated_torque =
# apply_torque*2). The first MK4 try used a FIXED 65 and the EPS still limped at highway speed (routes 110-112,
# verified transmitting @50Hz) -- because the OEM only recognizes "hands on" around |torque| > ~102, so 65 STILL
# read as hands-off. Fix: sit the FLOOR clearly above ~102 and scale up with the commanded angle like MK3 (more
# steering effort -> more apparent driver torque), capped below a real hard grab so a genuine override still
# passes through. Follows the commanded steer direction. Tunable on-road: raise the floor if it still limps,
# lower the cap if the ADAS flags implausible torque.
MK4_HANDS_ON_TORQUE = 120      # floor (was 65): above the OEM hands-on recognition point (~102)
MK4_HANDS_ON_TORQUE_MAX = 170  # cap: strong hands-on, still below the driver's real hard grabs (125-214)
MK4_HANDS_ON_ANGLE_GAIN = 8    # extra spoofed torque per deg of |apply_angle| (mimics MK3's dynamic scaling)

# MK4 lat_active (driver override hold, wheel handed back near center): see mk4_lat_latch.py
# MK4 HUD: below this speed controlsd drops latActive (standstill), but the LKAS icon stays on while engaged.
MK4_HUD_STANDSTILL_SPEED = 0.5  # m/s (controlsd standstill gate is 0.3)
# Cluster follow dashes from the driving personality (True) or the camera's own (False, ICC icon test).
MK4_CLUSTER_PERSONALITY_DASHES = False
# ICC on: re-TX the camera's 0x2AB untouched (test). Every 0x2AB ends in a freshness counter + 48-bit MAC
# (b56..63) we cannot recompute; if the cluster verifies it, any edited frame is dropped. The icon/Vmax went
# missing exactly in the sessions where none of our engaged frames matched the camera byte-for-byte (1c8/1c9
# forced dashes; 1d4 36:36 sent 83 vs camera 82; 1e6 43:04/62:26 sent 20/40 vs camera 30/45).
MK4_CLUSTER_PASSTHROUGH = True
# The cluster shows the camera's own set speed (0x2AB b22), which moves 5 km/h per wheel scroll click (route 1e8:
# 50->55->60->65; off-grid values go to the next multiple of 5). When openpilot raises its set speed on its own
# (gas-pedal release), inject UP clicks (0x254, one frame each, as a real click) to the camera until it catches up.
MK4_SPEED_SYNC_STEP = 5            # kph per camera click
MK4_SPEED_SYNC_GAP_FRAMES = 40     # 0.4 s between clicks: the camera's 10 Hz 0x2AB shows each step first
MK4_SPEED_SYNC_MAX_CLICKS = 25     # per target set speed, in case the camera ignores the clicks
MK4_SPEED_SYNC_GAS_FRAMES = 20     # a set-speed rise counts as a gas raise only within 0.2 s of the pedal (it lands 1-3 frames after release)
MK4_ANGLE_LPF_DT = 0.02            # the angle command runs at 50 Hz


def mk4_angle_lpf(prev: float, target: float, v_kph: float) -> float:
  """One step of the MK4 requested-angle low-pass (see CarControllerParams.MK4_ANGLE_LPF_*)."""
  tau = float(np.interp(v_kph, CarControllerParams.MK4_ANGLE_LPF_V, CarControllerParams.MK4_ANGLE_LPF_TAU))
  return prev + MK4_ANGLE_LPF_DT / (tau + MK4_ANGLE_LPF_DT) * (target - prev)


# MK4 regen-lead: BRAKE_GAS_STATE (regen enable) uses a light accel hysteresis so cruise chatter around
# 0 m/s^2 does not flip regen↔coast every frame (drive e6 jerk). BRAKE_OR_GAS_REQ / BRAKE_CMD still
# follow sign(accel) every frame — do NOT hold brake mode or pin GAS_CMD=0 across a deadband: that
# FAULTED the OEM ACC (drives 13e-146, "Cruise Fault: Restart the Car"). Regen MAGNITUDE stays the
# powertrain's call (driver Low/Normal/Heavy on the stalk selector); we only gate the enable state.
#
# Enter regen when accel <= REGEN_ON; leave when accel >= REGEN_OFF or long inactive. Band is small
# (~0.13 m/s^2) — enough for planner noise, not a deep coast-hold.
MK4_REGEN_ON_MS2 = -0.08
MK4_REGEN_OFF_MS2 = 0.05

# MK4 gas/brake anti-dither (route 1d4: 405 REQ 12<->13 flips in 10 min engaged, every 0.1-0.4 s while
# holding set speed on +/-0.01 m/s^2 planner noise; each flip jolted the car +/-0.2-0.3 m/s^2).
# Asymmetric so no frame is new to the OEM ACC: from gas mode, enter brake mode only at a real decel
# request (<= MK4_BRAKE_ON_MS2, same as regen-on); leave it as soon as accel >= 0, exactly as before.
# In between the frame is gas mode with GAS_CMD 0, the frame we already send at accel == 0. Never a
# brake request held at the -41 brake-off baseline (the 13e-146 fault). Below MK4_BRAKE_HYST_MIN_SPEED
# and while stopping, plain sign(accel) as before so stops and standstill hold are unchanged.
MK4_BRAKE_ON_MS2 = MK4_REGEN_ON_MS2
MK4_BRAKE_HYST_MIN_SPEED = 5.0  # m/s


class CarController(CarControllerBase):
  def __init__(self, dbc_names, CP):
    super().__init__(dbc_names, CP)
    self.params = CarControllerParams(self.CP)
    self.packer = CANPacker(dbc_names[Bus.main])
    self.apply_torque_last = 0
    self.apply_angle_last = 0.0
    self.angle_lpf = 0.0             # MK4: low-passed requested angle; follows the wheel while lateral is off
    self.CAN = gwmcan.CanBus(CP)
    self.accel = 0.0
    self.is_mk4 = CP.carFingerprint == CAR.GWM_HAVAL_H6_MK4
    self.VM = VehicleModel(CP)
    self.lat_latch = Mk4LatLatch()  # MK4: when the angle request is sent (see mk4_lat_latch.py)
    self.lat_active_out = False     # lat_active actually sent last frame (the EPS-fault gate in interface.py reads it)
    self.steer_cfg = gwmcan.MK4_STEER_CFG_ZERO  # MK4 STEER_CMD authority byte (OEM entry ramp, see gwmcan)
    self.steer_cmd_active_last = False
    self.regen_brake = False       # MK4: hysteretic REGEN state latch (BRAKE_GAS_STATE only; see MK4_REGEN_*)
    self.brake_mode = False        # MK4: last BRAKE_OR_GAS_REQ was brake (anti-dither; see MK4_BRAKE_*)
    # OEM cluster (0x2AB): latch last good set-speed + follow dashes so the Vmax icon stays solid
    # while engaged (OEM: icon always on when ACC active). Avoid thrashing distance every frame.
    self.acc_cluster_set_kph: float | None = None
    self.acc_cluster_follow: int | None = None
    self.enabled_prev = False        # MK4: falling-edge detect for the quiet-cancel grace
    self.long_active_prev = False    # MK4: falling-edge detect for the MADS brake-cancel grace
    self.cancel_demote_frames = 0    # MK4: frames left masking the camera's 0x0a standby step post-cancel (0x2AB)
    self.lkas_standby_frames = 0     # MK4: frames left showing LKAS_STATE 1 (not 0) after a full disengage (0x23D)
    self.exit_chime_frames = 0       # MK4: frames left hiding the camera's ACC-exit chime flag (0x2AB b17 0x04)
    self.exit_flag_seen = False
    self.acc_gas_override = False    # MK4: gas pressed while ACC was engaged (cluster keeps showing ICC on)
    self.speed_sync_wait = 0         # MK4: frames until the next set-speed UP click may be sent to the camera
    self.speed_sync_clicks = 0       # MK4: UP clicks sent since openpilot's set speed last rose
    self.speed_sync_armed = False    # MK4: openpilot's set speed rose and the camera has not caught up yet
    self.speed_sync_last_op: int | None = None
    self.speed_sync_gas_recent = 0   # MK4: frames left in which a set-speed rise is attributed to the gas pedal

  def update_quiet_cancel(self, CC, gas_pressed: bool, camera_deactivated: bool = False, camera_exit_flag: bool = False):
    # Quiet-cancel grace: on disengage, mask the camera's 0x1a->0x0a step on the 0x2AB re-TX (see
    # create_acc_cluster_mk4) and land on 0x12 ("available"). Re-engage clears it immediately.
    # MADS: a brake drops only longActive (enabled stays True for lateral), so the ACC grace must also
    # arm on the longActive falling edge (routes 107/109: 0x1a->0x0a OEM chime on every MADS brake).
    # Not on gas: the gas override path (0x1a<->0x2a) is silent and must keep following the camera.
    if CC.longActive:
      self.cancel_demote_frames = 0
    elif (self.enabled_prev and not CC.enabled) or (self.long_active_prev and not gas_pressed):
      self.cancel_demote_frames = 200  # ~2 s @100 Hz
    elif camera_deactivated and (CC.enabled or self.cancel_demote_frames > 0):
      # The camera holds CRUISE_STATE_2=1 (0x0a, "deactivated") for as long as the brake stays down, not
      # ~0.1 s, and right after a session the cluster sounds its loud take-over alarm (1 Hz double beep)
      # when it is shown 0x0a (off-state toggles with no recent session are silent) -- route 1b5 (cabin
      # mic): silent while 0x12 was masked, alarm 0.2 s after the 2 s grace ran out with the pedal still
      # down, alarm stopped at brake release. So hold the mask until the camera leaves 0x0a itself, and
      # also while lateral stays engaged (a brake in lat-only would leak it).
      self.cancel_demote_frames = max(self.cancel_demote_frames - 1, 1)
    else:
      self.cancel_demote_frames = max(0, self.cancel_demote_frames - 1)
    # LKAS standby is tied to the full disengage: MADS keeps lateral (and its HUD) through a brake.
    # Route 1b5: dropping LKAS_STATE 5 -> 0 on stalk UP set off the same alarm ~0.4 s later (the
    # steering request alone drops silently on every driver override); 5 -> 1 was silent on route 1b9.
    # But the cluster draws 1 as a red lane-keeping icon, so only bridge with it for ~2 s, then fall back
    # to the camera's idle 0.
    if CC.enabled:
      self.lkas_standby_frames = 0
    elif self.enabled_prev:
      self.lkas_standby_frames = 200  # ~2 s @100 Hz
    else:
      self.lkas_standby_frames = max(0, self.lkas_standby_frames - 1)
    # OEM "ACC exited" chime: on every ACC exit the camera sets 0x2AB b17 0x04 until ~0.5-2 s after the
    # brake is released, and the cluster double-beeps on it ~0.3 s after release unless the blinker is on.
    # Routes 1b5/1b9/1bb/1bc: 0x04 on all 12 ACC-exit brakes; chime on all but the blinker-held one and
    # one where 0x04 cleared during a standstill before release. Lateral-only brakes never set it and
    # are silent. The exit is the driver's own gesture and openpilot's UI already shows it, so hide the
    # flag from the cluster until the camera clears it (30 s cap). Forced disengages still alert via openpilot.
    if CC.longActive:
      self.exit_chime_frames = 0
    elif (self.enabled_prev and not CC.enabled) or (self.long_active_prev and not gas_pressed):
      self.exit_chime_frames = 3000  # 30 s cap @100 Hz
      self.exit_flag_seen = camera_exit_flag
    elif self.exit_chime_frames > 0:
      if camera_exit_flag:
        self.exit_flag_seen = True
      self.exit_chime_frames = 0 if (self.exit_flag_seen and not camera_exit_flag) else self.exit_chime_frames - 1
    # Gas override: longActive drops only while the pedal is down, ACC stays engaged. Route 1c8: passing
    # the camera through here showed 0x12/0x2a, so the ICC icon and Vmax went out while ACC was on.
    if not CC.enabled or not gas_pressed:
      self.acc_gas_override = False
    elif CC.longActive or self.long_active_prev or not self.enabled_prev:
      # also when engaged with the pedal already down (longActive never rose: 1d4 36:36 hid the icon)
      self.acc_gas_override = True
    self.enabled_prev = CC.enabled
    self.long_active_prev = CC.longActive

  def acc_cluster_args(self, CC, v_ego: float) -> dict:
    """Arguments for create_acc_cluster_mk4: ICC on (set speed + dashes) while ACC is engaged, gas
    override included; otherwise hide the ICC icon instead of the camera's stale 'available' set speed."""
    hud = CC.hudControl
    set_kph = None
    follow = None
    cruise_active = bool(CC.longActive or self.acc_gas_override)
    if cruise_active:
      raw = float(hud.setSpeed) * CV.MS_TO_KPH if hud.speedVisible else 0.0
      if 0.0 < raw < 200.0:
        self.acc_cluster_set_kph = raw
      # Hold last good set while engaged even if one frame publishes 255/unset
      set_kph = self.acc_cluster_set_kph
      if set_kph is None and v_ego > 0.5:
        # First-engage race before VCruiseHelper init: show vEgo floor 20 like cruise.py
        set_kph = float(np.clip(v_ego * CV.MS_TO_KPH, 30.0, 145.0))  # the camera's floor
        self.acc_cluster_set_kph = set_kph
      # Follow dashes: map personality 1..3 -> OEM wire 1..4 (the cluster shows only 3 dashes); only update latch on change.
      # Default to 3 if HUD has not published bars yet — OEM dist 0 = "disabled" (no ICC icon).
      # Test (routes 1c8/1c9): the cluster drew the ICC icon only on camera frames with 2-3 dashes and never
      # on ours, which always had 1 (personality 1 bar). Keep the camera's own dashes while engaged.
      if MK4_CLUSTER_PERSONALITY_DASHES:
        if hud.leadDistanceBars > 0:
          new_follow = 4 if hud.leadDistanceBars >= 3 else int(hud.leadDistanceBars)
          if self.acc_cluster_follow is None or new_follow != self.acc_cluster_follow:
            self.acc_cluster_follow = new_follow
        if self.acc_cluster_follow is None:
          self.acc_cluster_follow = 3
        follow = self.acc_cluster_follow
    else:
      self.acc_cluster_set_kph = None
      self.acc_cluster_follow = None
    return dict(
      passthrough=cruise_active and MK4_CLUSTER_PASSTHROUGH,
      set_speed_kph=set_kph,
      follow_dashes=follow,
      cruise_active=cruise_active,
      cancel_demote=self.cancel_demote_frames > 0,
      hide_exit_chime=self.exit_chime_frames > 0,
      # Also during the quiet-cancel grace, so a cancel is one cluster change (0x1a -> 0x12 without dashes).
      hide_icc=not cruise_active,
    )

  # card.py publishes why steering is held off (gwmLatState) from these
  @property
  def override_active(self) -> bool:
    return self.lat_latch.override_active

  @property
  def return_wait(self) -> bool:
    return self.lat_latch.return_wait

  @staticmethod
  def lane_change_dir(CC, CS) -> int:
    """+1 / -1 while lane change assist is on toward the driver's blinker (controlsd sets CC.left/rightBlinker for any
    lane change state but off: preLaneChange too, i.e. blinker on with lateral active, at most 10 s), at lane change speed
    and with that blind spot clear; else 0 (see MK4_LAT_LC_GRAB)."""
    if CS.out.vEgo < MK4_LANE_CHANGE_MIN_SPEED:  # same speed DesireHelper uses
      return 0
    if CS.out.leftBlinker and not CS.out.rightBlinker and CC.leftBlinker and not CS.out.leftBlindspot:
      return 1
    if CS.out.rightBlinker and not CS.out.leftBlinker and CC.rightBlinker and not CS.out.rightBlindspot:
      return -1
    return 0

  def angle_command(self, target_angle: float, CS, lat_active: bool) -> float:
    """Angle path: MK4 low-pass, the clamp around the measured wheel, then the VM jerk/accel limits and the MK4
    low-speed rate cap. The clamp acts on the target, before the rate limits: applied after them, a band change
    (4 -> 1 deg when A_RX leaves 1) or a fast wheel moved the command further in one frame than the panda allows,
    the panda blocked it and kept blocking every frame that stayed more than its step from the wheel.
    The low-pass state is reconciled with the final command (anti-windup): while the clamp holds the command near
    the wheel, the filter must not keep integrating the target (Terra X1: a 20 deg target held off at 0 deg pushed
    1 -> 4 deg the old way after the target reversed)."""
    if self.is_mk4:
      # start from the wheel on every engage (bumpless), then low-pass the model's frame-to-frame jitter
      self.angle_lpf = (mk4_angle_lpf(self.angle_lpf, target_angle, float(CS.out.vEgoRaw) * CV.MS_TO_KPH)
                        if lat_active else float(CS.out.steeringAngleDeg))
      target_angle = self.angle_lpf
    # MK4: stop the command from winding far past the measured wheel during EPS under-execution
    # (see MK4_ANGLE_ERROR_MAX). When the EPS is not granting angle authority (A_RX != 1), use a
    # tighter band so we don't keep pushing opposite-signed commands into a non-tracking EPS.
    # MK3 (torque path) is unaffected.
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
    # MK4 low-speed hunt damp: VM jerk already softens with v^2, but routes 70/72/73 still had
    # cmd reversals 2–3× the wheel below ~40 kph. Extra rate schedule on top of MAX_ANGLE_RATE.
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

  def speed_sync_click(self, CC, acc_stock_raw: bytes, gas_pressed: bool) -> bool:
    """True when an UP click should be sent to the camera this frame, so its set speed (the one the cluster shows)
    catches up with openpilot's after a gas-pedal raise. Armed only when openpilot's own set speed rises: a driver
    scroll moves the camera ~0.5 s before openpilot (carstate long-press stretch), so a DOWN click must not be undone,
    and a stale set speed on re-engage must not click. Clicks only while ACC is engaged and the camera is activated."""
    hud = CC.hudControl
    op_kph = int(round(float(hud.setSpeed) * CV.MS_TO_KPH)) if hud.speedVisible else 0
    valid = 0 < op_kph < 200
    cam_next = (acc_stock_raw[22] // MK4_SPEED_SYNC_STEP + 1) * MK4_SPEED_SYNC_STEP
    self.speed_sync_gas_recent = MK4_SPEED_SYNC_GAS_FRAMES if gas_pressed else max(0, self.speed_sync_gas_recent - 1)
    if valid:
      if self.speed_sync_last_op is not None and op_kph != self.speed_sync_last_op:
        # arm only when openpilot rose and the camera is behind (a driver UP click moves the camera first)
        # and only right after the gas pedal: a delayed wheel-UP step must not arm (Terra T1: UP then a quick DOWN
        # returns the camera to 60 before openpilot reaches 65; arming there would click the camera back to 65)
        # A rise during a sync already under way (e.g. a wheel UP while catching up) keeps it going (Terra X2).
        # A sync under way survives a wheel DOWN step (openpilot lowers its target 5, the camera is still behind it;
        # Neon S1). Arming itself still needs the gas rise.
        rose_on_gas = op_kph > self.speed_sync_last_op and self.speed_sync_gas_recent > 0
        self.speed_sync_armed = cam_next <= op_kph and (rose_on_gas or self.speed_sync_armed)
        self.speed_sync_clicks = 0
        self.speed_sync_wait = MK4_SPEED_SYNC_GAP_FRAMES  # let the camera settle first
      self.speed_sync_last_op = op_kph
    else:
      self.speed_sync_last_op = None  # set speed hidden (disengaged): the next engage is not a rise (Neon X3)
    # lat-only / disengaged: a stale set speed must not click on re-engage. Checked before the wait (a brake during it
    # counts too), and the gas pedal's recent window covers the frames longActive takes to come back after a gas tap
    # mid-sync, which otherwise dropped the sync and left the camera behind (Neon S1).
    if not (CC.longActive or gas_pressed or self.speed_sync_gas_recent > 0):
      self.speed_sync_armed = False
    if self.speed_sync_wait > 0:
      self.speed_sync_wait -= 1
      return False
    cam_active = ((acc_stock_raw[18] >> 3) & 0x7) == 3
    if not (self.speed_sync_armed and valid and CC.longActive and cam_active and not gas_pressed):
      return False
    if cam_next > op_kph or self.speed_sync_clicks >= MK4_SPEED_SYNC_MAX_CLICKS:
      self.speed_sync_armed = False
      return False
    self.speed_sync_clicks += 1
    self.speed_sync_wait = MK4_SPEED_SYNC_GAP_FRAMES
    return True

  def long_braking(self, accel: float, long_active: bool, stopping: bool, v_ego: float) -> bool:
    """MK4 BRAKE_OR_GAS_REQ decision (True = brake mode) with the asymmetric anti-dither, see MK4_BRAKE_*."""
    braking = accel < 0
    if long_active and not stopping and v_ego > MK4_BRAKE_HYST_MIN_SPEED and not self.brake_mode:
      braking = accel <= MK4_BRAKE_ON_MS2
    self.brake_mode = braking and long_active
    return braking

  def hud_steer_required(self, CC, CS) -> bool:
    # MK4: latActive drops at standstill (steerAtStandstill=False) while lateral stays engaged, which
    # stepped LKAS 5->0->5 on the cluster at every stop (routes 107/109). Keep LKAS shown through a
    # stop while engaged; a real disengage still clears it via the LKAS demote.
    if self.is_mk4:
      return bool(CC.latActive or (CC.enabled and CS.out.vEgo < MK4_HUD_STANDSTILL_SPEED))
    return bool(CC.latActive)

  def update(self, CC, CS, now_nanos):
    can_sends = []
    actuators = CC.actuators
    if self.is_mk4:
      lat_active = self.lat_latch.update(CC.latActive, CS.out.steeringTorque, CS.out.steeringAngleDeg,
                                         actuators.steeringAngleDeg, CS.out.vEgoRaw * CV.MS_TO_KPH, self.lane_change_dir(CC, CS))

      camera_deactivated = CS.acc_stock_raw is not None and (CS.acc_stock_raw[18] & 0x38) == 0x08
      camera_exit_flag = CS.acc_stock_raw is not None and bool(CS.acc_stock_raw[17] & 0x04)
      self.update_quiet_cancel(CC, CS.out.gasPressed, camera_deactivated, camera_exit_flag)
    else:
      lat_active = CC.latActive and abs(CS.out.steeringTorque) < MAX_USER_TORQUE
    self.lat_active_out = lat_active

    # Increment counter so cancel is prioritized even without openpilot longitudinal
    if CC.cruiseControl.cancel:
      counter = gwmcan.next_counter(CS.steer_and_ap_stalk_msg['COUNTER'])
      can_sends.append(gwmcan.create_buttons_command(
        self.packer,
        self.CAN,
        counter,
        CS.steer_and_ap_stalk_msg,
        cancel_command=True,
      ))

    if self.frame % 2 == 0: # 50 Hz
      if self.CP.steerControlType == SteerControlType.angle:
        # MK4: 14-bit angle command (STEER_REQUEST) in STEER_CMD. Command the controller's wheel angle straight
        # through, then limit lateral jerk + accel via the vehicle model (Tesla-style). The helper holds the
        # current wheel angle when not lat_active, giving a bumpless hand-back on driver override.
        apply_angle = self.angle_command(actuators.steeringAngleDeg, CS, lat_active)
        # OEM entry ramp of the authority byte: request at 0x81 until the EPS reports it obeys (A_RX = 1), then +4 per
        # frame up to 0xE5 (gwmcan). The camera held 3F/81 for 4 frames waiting for A_RX (route 1d4--12). Once started
        # the ramp never stalls: an A_RX dip mid-ramp must not park the byte at a value the EPS was never seen to hold.
        if lat_active:
          eps_obeying = int(CS.eps_stock_values.get("A_RX_STEER_REQUESTED", 1)) == 1
          if not self.steer_cmd_active_last:
            self.steer_cfg = gwmcan.MK4_STEER_CFG_ZERO
          elif eps_obeying or self.steer_cfg > gwmcan.MK4_STEER_CFG_ZERO:
            self.steer_cfg = min(gwmcan.MK4_STEER_CFG_FULL, self.steer_cfg + gwmcan.MK4_STEER_CFG_RAMP_STEP)
        else:
          self.steer_cfg = gwmcan.MK4_STEER_CFG_ZERO
        self.steer_cmd_active_last = lat_active
        can_sends.append(gwmcan.create_steer_command_angle(
          self.packer,
          self.CAN,
          camera_stock_values=CS.camera_stock_values,
          apply_angle=apply_angle,
          lat_active=lat_active,
          angle_cfg=self.steer_cfg,
        ))
        self.apply_angle_last = apply_angle

        # MK4 hands-on keepalive: re-transmit the EPS 0x147 frame to the camera. The panda never forwards the
        # stock 0x147 main->camera while this safety mode is active (TX config has .check_relay=true), so we are
        # the camera's ONLY source of EPS feedback whenever onroad -- engaged OR not. Send every frame like the
        # MK3 create_wheel_touch does; while engaged patch in a dynamic hands-on torque (floor/cap/angle-gain
        # from highway limp analysis) so the ADAS never runs its hands-off warning/safe-stop escalation, and
        # let a real driver grab pass through. Disengaged, the real torque is re-encoded unchanged.
        if CS.eps_stock_raw is not None:
          spoof_torque = int(CS.out.steeringTorque)
          if CC.enabled:
            mag = min(MK4_HANDS_ON_TORQUE_MAX, MK4_HANDS_ON_TORQUE + MK4_HANDS_ON_ANGLE_GAIN * abs(apply_angle))
            if abs(spoof_torque) <= mag:
              spoof_torque = int(mag if apply_angle >= 0 else -mag)
          can_sends.append(gwmcan.create_wheel_touch_mk4(self.CAN, CS.eps_stock_raw, spoof_torque))
      else:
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

      # Longitudinal control
      if self.CP.openpilotLongitudinalControl:
        standstill = actuators.longControlState == LongCtrlState.stopping
        self.accel = float(np.clip(actuators.accel, CarControllerParams.ACCEL_MIN, CarControllerParams.ACCEL_MAX))
        if self.accel < 0:
          accel = - abs(self.accel / CarControllerParams.ACCEL_MIN)
        else:
          accel = self.accel / CarControllerParams.ACCEL_MAX
        # braking (BRAKE_OR_GAS_REQ / cmds): sign of accel; MK4 adds the anti-dither entry threshold.
        # regen_brake (BRAKE_GAS_STATE only): light hysteresis — see MK4_REGEN_* above.
        braking = self.accel < 0
        if self.is_mk4:
          braking = self.long_braking(self.accel, CC.longActive, standstill, CS.out.vEgo)
          if not CC.longActive:
            self.regen_brake = False
          elif self.accel <= MK4_REGEN_ON_MS2:
            self.regen_brake = True
          elif self.accel >= MK4_REGEN_OFF_MS2:
            self.regen_brake = False
        can_sends.append(gwmcan.create_longitudinal_command(
          self.packer,
          self.CAN,
          longitudinal_stock_values=CS.longitudinal_stock_values,
          accel=accel,
          active=CC.longActive,
          standstill=standstill,
          is_mk4=self.is_mk4,
          regen=self.regen_brake,
          braking=braking,
          longitudinal_stock_raw=CS.acc_cmd_stock_raw if self.is_mk4 else None,
        ))

    if self.frame % 5 == 0:  # 20 Hz
      # HUD updates
      can_sends.append(gwmcan.create_hud_command(
        self.packer,
        self.CAN,
        hud_stock_values=CS.hud_stock_values,
        steer_required=self.hud_steer_required(CC, CS),
        is_mk4=self.is_mk4,
        hud_stock_raw=CS.hud_stock_raw if self.is_mk4 else None,
        lkas_standby=self.is_mk4 and self.lkas_standby_frames > 0,
      ))

    # MK4 OP_CRUISE: re-TX camera ACC (0x2AB) onto main with openpilot set speed so the Haval
    # cluster tracks VCruiseHelper. Match OEM camera rate (~10 Hz; panda RX check 10U).
    # Always re-TX while we hold the relay slot. While engaged: keep set-speed + CRUISE activated
    # latched (OEM keeps the Vmax icon solid whenever ACC is on — intermittent chrome was from
    # frozen camera state + thrashing distance on every personality tick).
    if self.frame % 10 == 0:  # 10 Hz
      if self.is_mk4 and self.CP.openpilotLongitudinalControl and CS.acc_stock_raw is not None:
        can_sends.append(gwmcan.create_acc_cluster_mk4(self.CAN, CS.acc_stock_raw, **self.acc_cluster_args(CC, CS.out.vEgo)))
    if self.is_mk4 and self.CP.openpilotLongitudinalControl and CS.acc_stock_raw is not None:
      if self.speed_sync_click(CC, CS.acc_stock_raw, CS.out.gasPressed):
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
