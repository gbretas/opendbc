from typing import cast

from opendbc.car import structs, get_safety_config, Bus, create_button_events
from opendbc.car.can_definitions import CanData
from opendbc.car.interfaces import CarInterfaceBase
from opendbc.car.gwm.carcontroller import CarController
from opendbc.car.gwm.carstate import CarState
from opendbc.car.gwm.values import CAR, GwmSafetyFlags

SteerControlType = structs.CarParams.SteerControlType

ButtonType = structs.CarState.ButtonEvent.Type
# MK4 (angle control) hands-off latch for the steerTempUnavailable counter. The angle-path EPS flips
# A_RX_STEER_REQUESTED to 2 ("driver override") at modest driver torque, so A_RX!=1 alone is NOT a
# fault — it's a normal hands-on override. GWM exposes no dedicated EPS-inhibited signal (cf. Tesla
# EAC_INHIBITED / Ford EPAS_Failure), so fault only when the EPS stops AND the driver isn't the cause:
# the wheel hasn't been grabbed recently. A genuine hands-off limp keeps driver torque ~0.
MK4_GRAB_TORQUE = 80          # |driver torque| marking a deliberate hands-on override
MK4_GRAB_HOLD_FRAMES = 150    # ~1.5 s: keep treating the wheel as hands-on after the last grab
# A_RX==2 is NOT sufficient for a fault: at highway speed the EPS flips it to 2 for ~1 s while still executing
# the command hands-off (route 103 seg10/11/12: A_RX=2 ~1 s, |actual-command| <= 0.6 deg, torque < 17 -> a
# spurious "TAKE CONTROL"). So the fault also needs the wheel off the latcontrol DESIRED angle, for longer than
# those episodes. Not the applied command: while A_RX != 1 the carcontroller clamps that to +-1 deg of the wheel
# (MK4_ANGLE_ERROR_MAX_NOT_OBEYING), so "applied vs wheel > 3 deg" could never hold together with A_RX != 1 and the
# fault never fired (full review 2026-11-22). Routes 1d4/1e8/1ec (298 min): latActive + A_RX != 1 + no grab +
# |desired - wheel| > 3 deg never lasted more than 18 frames.
MK4_ANGLE_TRACK_ERR = 3.0     # deg; |steeringAngleDeg - desired angle| above this = wheel off the plan
MK4_EPS_FAULT_FRAMES = 150    # 1.5 s; the spurious highway A_RX=2 episodes last ~1 s

# GAS_PEDAL, GEAR_STALK: the MK4 safety mode depends on both and no MK3 sends them (3 public MK3 routes)
MK4_ONLY_MSGS = frozenset({0xB5, 0xC7})


def append_button_events(ret: structs.CarState, extra: list) -> None:
  """Append to ret.buttonEvents. capnp: assigning a list built from ret.buttonEvents' own elements zeroes them
  (every carstate button became unknown/released, so stalk-UP cancel never reached openpilot: route 1ec 74:25
  controlsMismatch). Copy them out first, and only touch the list when there is something to add."""
  if extra:
    old = [structs.CarState.ButtonEvent(pressed=b.pressed, type=b.type) for b in ret.buttonEvents]
    ret.buttonEvents = [*old, *extra]


class CarInterface(CarInterfaceBase):
  CarState = CarState
  CarController = CarController

  # Personality sync: frames between synthetic gap-button pulses, so openpilot's personality
  # feedback (hudControl.leadDistanceBars) can round-trip before the next pulse
  GAC_SYNC_INTERVAL = 25

  def __init__(self, CP):
    super().__init__(CP)
    self.enabled = False
    self.lat_active = False
    self.mk4_eps_fault = False    # latched until disengage, see update()
    self.isEPSobeying = True
    self.steer_fault_temporary_counter = 0
    self.recent_grab = 0    # MK4: frames remaining in the hands-on hold-off (see MK4_GRAB_* above)
    self.last_desired_angle = 0.0    # MK4: last latcontrol desired angle, for the tracking-error fault gate
    self.current_personality = 0
    self.pcm_follow_distance = 0
    self.press_gac_button = False
    self.last_gac_press_frame = -self.GAC_SYNC_INTERVAL    # self.frame comes from CarInterfaceBase

  def apply(self, c: structs.CarControl, now_nanos: int | None = None) -> tuple[structs.CarControl.Actuators, list[CanData]]:
    CC = c
    self.enabled = CC.enabled
    self.lat_active = CC.latActive
    hud_control = CC.hudControl
    self.current_personality = hud_control.leadDistanceBars
    # The desired angle, not the applied one (see MK4_ANGLE_TRACK_ERR). Route 00000002 seg14 once raised a false
    # TAKE CONTROL on desired vs wheel ~9.6 deg; that was a hands-on override, which the grab hold-off and the
    # 1.5 s count now exclude.
    self.last_desired_angle = float(CC.actuators.steeringAngleDeg)
    ret = super().apply(CC, now_nanos)
    if self.CP.carFingerprint == CAR.GWM_HAVAL_H6_MK4:
      # What the carcontroller actually requested, not CC.latActive: while it leaves the wheel idle (driver override hold,
      # waiting for the wheel back near center) the EPS is not meant to obey, and a hold longer than the 1.5 s grab
      # hold-off with light hands raised a false steerFaultTemporary latched until disengage (Neon, P3 review).
      self.lat_active = cast(CarController, self.CC).lat_active_out
    return ret

  def update(self, can_packets):
    # MK4: stash the raw EPS RX_STEER_RELATED (0x147) frame off the main bus so the carcontroller can re-transmit
    # it to the camera (hands-on keepalive). The DBC doesn't model the whole 64-byte frame, so we forward raw
    # bytes and patch only the driver-torque field there (see gwmcan.create_wheel_touch_mk4). can_packets is a
    # list of (nanos, [(address, dat, src), ...]) tuples (see can_capnp_to_list) -- index, don't attribute.
    if self.CP.carFingerprint == CAR.GWM_HAVAL_H6_MK4:
      # the CANParser reads a frame of any length: drop the ones whose length is not the DBC's (the panda accepts no other),
      # so that carstate and the panda judge the same frames (mk4_stalk)
      sizes = {(cp.bus, addr): cp.dbc.addr_to_msg[addr].size for cp in self.can_parsers.values() for addr in cp.addresses}
      can_packets = [(t, [m for m in msgs if sizes.get((m[2], m[0]), len(m[1])) == len(m[1])]) for t, msgs in can_packets]
      CS = cast(CarState, self.CS)
      CS.steer_cmd_stock_raws = []
      CS.acc_cmd_stock_raws = []
      for _, msgs in can_packets:
        for address, dat, src in msgs:
          if address == 0x147 and src == 0:
            CS.eps_stock_raw = bytes(dat)
          # Camera ACC (0x2AB) on cam bus, re-TXed to main for the cluster (create_acc_cluster_mk4)
          if address == 0x2AB and src == 2:
            CS.acc_stock_raw = bytes(dat)
          # STEER_CMD / ACC_CMD / LATERAL_STATE: raw camera frames, the packer would zero the bytes the DBC does not model
          if address == 0x12B and src == 2:
            CS.steer_cmd_stock_raws.append(bytes(dat))
          if address == 0x143 and src == 2:
            CS.acc_cmd_stock_raws.append(bytes(dat))
          if address == 0x23D and src == 2:
            CS.hud_stock_raw = bytes(dat)

    ret = super().update(can_packets)

    # read AFTER super().update() has parsed this cycle's packets, so these are same-epoch with ret
    self.isEPSobeying = self.can_parsers[Bus.main].vl["RX_STEER_RELATED"]["A_RX_STEER_REQUESTED"] == 1
    self.pcm_follow_distance = self.can_parsers[Bus.cam].vl["ACC"]["CAR_DISTANCE_SELECTION"]

    # steerTempUnavailable: count a fault only when the EPS stops obeying AND it isn't the driver's doing.
    if self.CP.carFingerprint == CAR.GWM_HAVAL_H6_MK4:
      # (a) wheel wasn't grabbed recently (hands-off override hold-off — see MK4_GRAB_* note above), and
      # (b) the wheel is actually diverging from the command (a genuine limp/override drifts off; a spurious
      #     highway A_RX==2 stays glued to it — see MK4_ANGLE_TRACK_ERR note above). Both gates required.
      # ret.steeringTorque is B_RX_DRIVER_TORQUE (set in carstate), same epoch as the rest of ret
      self.recent_grab = MK4_GRAB_HOLD_FRAMES if abs(ret.steeringTorque) > MK4_GRAB_TORQUE else max(0, self.recent_grab - 1)
      hands_on = self.recent_grab > 0
      not_tracking = abs(ret.steeringAngleDeg - self.last_desired_angle) > MK4_ANGLE_TRACK_ERR
      self.steer_fault_temporary_counter = (self.steer_fault_temporary_counter + 1) \
                                            if (self.lat_active and not self.isEPSobeying and not hands_on and not_tracking) else 0
      # Latched until disengage: controlsd drops latActive on the fault, which zeroes the counter above, so an
      # unlatched fault cleared the next frame and the soft disable bounced back to enabled every ~1.5 s.
      self.mk4_eps_fault = self.enabled and (self.mk4_eps_fault or self.steer_fault_temporary_counter > MK4_EPS_FAULT_FRAMES)
      ret.steerFaultTemporary |= self.mk4_eps_fault
    else:
      self.steer_fault_temporary_counter = (self.steer_fault_temporary_counter + 1) if (self.lat_active and not self.isEPSobeying) \
                                            else 0
      ret.steerFaultTemporary |= self.steer_fault_temporary_counter > 100

    # Driving personality mirrors the OEM follow-distance dash (MK3 and MK4). The MK4 cluster shows only 3 dashes, like
    # openpilot's 3 personalities, but the camera's CAR_DISTANCE_SELECTION takes 1..4 on the wire (wire->cluster mapping
    # unconfirmed; wire 3 and 4 both map to the farthest here). While they disagree, pulse gap-adjust
    # press/release pairs (openpilot cycles on release), rate-limited so leadDistanceBars can catch up.
    # MK4: the wheel distance buttons move the camera's dash up/down (routes 1d4/1e6, also while engaged), but
    # openpilot only cycles one way on any press, so the cluster dashes and the personality drifted apart (1e8).
    # The camera's own 0x2AB reaches the cluster untouched (MAC), so the dash is the source of truth.
    # Only with openpilot longitudinal: selfdrived cycles the personality only then, so on stock ACC the pulses
    # would never bring the two into sync and would run for the whole drive.
    if self.CP.openpilotLongitudinalControl:
      append_button_events(ret, self.personality_sync_events())
    return ret

  def personality_sync_events(self) -> list:
    """One gap-adjust press/release pair at a time while the personality (leadDistanceBars) differs from the
    OEM wire dash (1..4, 4 folded to 3; the MK4 cluster shows 3 dashes); see update()."""
    prev_gac_button = self.press_gac_button
    if self.press_gac_button:
      self.press_gac_button = False    # always complete the press with a release
    else:
      target_personality = min(int(self.pcm_follow_distance), 3)
      # current_personality is 0 until apply() has seen leadDistanceBars: no blind pulses at startup
      out_of_sync = self.pcm_follow_distance > 0 and self.current_personality > 0 and target_personality != self.current_personality
      if out_of_sync and (self.frame - self.last_gac_press_frame) >= self.GAC_SYNC_INTERVAL:
        self.press_gac_button = True
        self.last_gac_press_frame = self.frame
    self.frame += 1
    return create_button_events(int(self.press_gac_button), int(prev_gac_button), {1: ButtonType.gapAdjustCruise})

  @staticmethod
  def _get_params(ret: structs.CarParams, candidate, fingerprint, car_fw, alpha_long, is_release, docs) -> structs.CarParams:
    ret.brand = 'gwm'

    ret.safetyConfigs = [get_safety_config(structs.CarParams.SafetyModel.gwm)]

    ret.dashcamOnly = False

    ret.steerActuatorDelay = 0.3
    ret.steerLimitTimer = 0.4
    ret.steerAtStandstill = False

    if candidate == CAR.GWM_HAVAL_H6_MK4:
      # The platform can be forced (FINGERPRINT env): never control a car without the messages only the MK4 has
      ret.dashcamOnly = not docs and not MK4_ONLY_MSGS.issubset(fingerprint[0])

      # Angle-based steering: do NOT call configure_torque_tune — controlsd would
      # call update_live_torque_params on LatControlAngle which doesn't implement it.
      ret.steerControlType = SteerControlType.angle
      # steerSaturated timer 0.4 -> 1.0 s: routes 107/109 fired "turn exceeds limit" 11/19x (23/49 s of
      # promptRepeat) on sub-second EPS under-holds the driver can't act on; see latcontrol_angle's
      # lat-accel threshold for the other half of the de-noise.
      ret.steerLimitTimer = 1.0
      # 0.08 was at the extreme low end of opendbc (most cars 0.10–0.20; MK3 GWM is 0.30).
      # Route 00000003 showed steering oscillation (cmd hunting ±2–7°); raised toward the
      # common angle-car band so the planner does not over-correct a lagging EPS.
      # 0.15→0.20 helped stop-and-go; routes 70/72/73 still hunted at <40 kph (cmd rev >> wheel).
      # 0.20→0.28 + speed-scaled rate in carcontroller (MK4_ANGLE_RATE_*). If parking turns feel
      # sluggish, drop delay toward 0.24 before raising the low-speed rate.
      ret.steerActuatorDelay = 0.28
      # MK4 owns its own cruise loop: openpilot manages engagement + set-speed from the wheel buttons
      # (carstate buttonEvents). The camera's ACC_SPEED_SELECTION freezes, so carcontroller re-TXes 0x2AB
      # onto main for the OEM cluster (create_acc_cluster_mk4).
      ret.pcmCruise = False
      # Tell the panda to arm controls off the DOWN detent of the stalk (0xC7 GEAR_STALK) instead of msg 161
      # bit47, the engage source in carstate (whose rules are narrower, see mk4_stalk).
      ret.safetyConfigs[-1].safetyParam |= GwmSafetyFlags.OP_CRUISE.value
      # Validate the 14-bit angle command in the panda (lateral accel/jerk limits via the vehicle model)
      ret.safetyConfigs[-1].safetyParam |= GwmSafetyFlags.ANGLE_CONTROL.value
    else:
      ret.steerControlType = structs.CarParams.SteerControlType.torque
      CarInterfaceBase.configure_torque_tune(candidate, ret.lateralTuning)

    ret.radarUnavailable = True

    ret.alphaLongitudinalAvailable = True
    if alpha_long:
      ret.openpilotLongitudinalControl = True
      ret.safetyConfigs[-1].safetyParam |= GwmSafetyFlags.LONG_CONTROL.value

      ret.longitudinalActuatorDelay = 0.25
      ret.stopAccel = -0.75
      ret.longitudinalTuning.kiBP = [0.]
      ret.longitudinalTuning.kiV = [0.4]

    return ret
