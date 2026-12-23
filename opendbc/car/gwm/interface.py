from typing import cast

from opendbc.car import structs, get_safety_config, Bus, create_button_events
from opendbc.car.can_definitions import CanData
from opendbc.car.interfaces import CarInterfaceBase
from opendbc.car.gwm.carcontroller import CarController
from opendbc.car.gwm.carstate import CarState
from opendbc.car.gwm.values import CAR, GwmSafetyFlags

SteerControlType = structs.CarParams.SteerControlType

ButtonType = structs.CarState.ButtonEvent.Type
# MK4 EPS fault: A_RX_STEER_REQUESTED leaves 1 on a driver override, and when the EPS lets go, which the carcontroller's re-arm
# solves in under 1 s. It is a fault only hands off, off the desired angle and for longer than that. Not the applied angle: the
# carcontroller keeps it at the wheel while A_RX_STEER_REQUESTED is not 1.
MK4_GRAB_TORQUE = 80
MK4_GRAB_HOLD_FRAMES = 150  # hands on for 1.5 s after the last grab
MK4_ANGLE_TRACK_ERR = 3.0  # deg
MK4_EPS_FAULT_FRAMES = 150
MK4_ACC_OFF_FRAMES = 50  # the camera's ACC can start up to 0.25 s after openpilot

# GAS_PEDAL, GEAR_STALK: the MK4 safety mode needs both, and no MK3 sends them
MK4_ONLY_MSGS = frozenset({0xB5, 0xC7})


def append_button_events(ret: structs.CarState, extra: list) -> None:
  """capnp zeroes a list's elements when it is assigned to itself: copy them first"""
  if extra:
    old = [structs.CarState.ButtonEvent(pressed=b.pressed, type=b.type) for b in ret.buttonEvents]
    ret.buttonEvents = [*old, *extra]


class CarInterface(CarInterfaceBase):
  CarState = CarState
  CarController = CarController

  # frames between distance button presses, for leadDistanceBars to come back
  DISTANCE_SYNC_INTERVAL = 25

  def __init__(self, CP):
    super().__init__(CP)
    self.enabled = False
    self.lat_active = False
    self.long_active = False
    self.mk4_eps_fault = False
    self.isEPSobeying = True
    self.steer_fault_temporary_counter = 0
    self.acc_off_frames = 0
    self.recent_grab = 0
    self.last_desired_angle = 0.0
    self.distance_bars = 0
    self.pcm_follow_distance = 0
    self.distance_button = 0
    self.last_distance_press_frame = -self.DISTANCE_SYNC_INTERVAL

  def apply(self, c: structs.CarControl, now_nanos: int | None = None) -> tuple[structs.CarControl.Actuators, list[CanData]]:
    CC = c
    self.enabled = CC.enabled
    self.lat_active = CC.latActive
    self.long_active = CC.longActive
    hud_control = CC.hudControl
    self.distance_bars = hud_control.leadDistanceBars
    self.last_desired_angle = float(CC.actuators.steeringAngleDeg)
    ret = super().apply(CC, now_nanos)
    if self.CP.carFingerprint == CAR.GWM_HAVAL_H6_MK4:
      # what the carcontroller requested: with the wheel left to the driver, the EPS is not meant to obey
      self.lat_active = cast(CarController, self.CC).lat_active_out
    return ret

  def update(self, can_packets):
    if self.CP.carFingerprint == CAR.GWM_HAVAL_H6_MK4:
      if can_packets and not isinstance(can_packets[0], (list, tuple)):  # a single packet, as the CANParser takes it
        can_packets = [can_packets]
      CS = cast(CarState, self.CS)
      # the panda blocks these: the carcontroller patches the raw frames and sends each once
      raws: dict[tuple[int, int], list[bytes]] = {(0, 0x147): [], (2, 0x12B): [], (2, 0x143): [], (2, 0x2AB): [], (2, 0x23D): []}
      for _, msgs in can_packets:
        for address, dat, src in msgs:
          if (src, address) in raws:
            raws[(src, address)].append(bytes(dat))
      CS.eps_stock_raws, CS.steer_cmd_stock_raws, CS.acc_cmd_stock_raws, CS.acc_stock_raws, CS.hud_stock_raws = raws.values()
      if CS.acc_stock_raws:
        CS.acc_stock_raw = CS.acc_stock_raws[-1]

    ret = super().update(can_packets)

    self.isEPSobeying = self.can_parsers[Bus.main].vl["RX_STEER_RELATED"]["A_RX_STEER_REQUESTED"] == 1
    self.pcm_follow_distance = self.can_parsers[Bus.cam].vl["ACC"]["CAR_DISTANCE_SELECTION"]

    if self.CP.carFingerprint == CAR.GWM_HAVAL_H6_MK4:
      self.recent_grab = MK4_GRAB_HOLD_FRAMES if abs(ret.steeringTorque) > MK4_GRAB_TORQUE else max(0, self.recent_grab - 1)
      hands_on = self.recent_grab > 0
      not_tracking = abs(ret.steeringAngleDeg - self.last_desired_angle) > MK4_ANGLE_TRACK_ERR
      fault = self.lat_active and not self.isEPSobeying and not hands_on and not_tracking
      self.steer_fault_temporary_counter = self.steer_fault_temporary_counter + 1 if fault else 0
      # out of re-arm attempts: the EPS steers no more, however close to the plan the wheel is
      refused = self.steer_fault_temporary_counter > MK4_EPS_FAULT_FRAMES or \
                (cast(CarController, self.CC).eps_rearm.gave_up and not hands_on)
      # latched until disengage: the fault drops latActive, which zeroes the counter
      self.mk4_eps_fault = self.enabled and (self.mk4_eps_fault or refused)
      ret.steerFaultTemporary |= self.mk4_eps_fault

      # With the camera's own ACC inactive, the car takes openpilot's gas but not its brake, unless it was already braking. At a
      # long standstill the camera lets go too, but the car stays put and the ACC is back when openpilot pulls away.
      acc_off = self.can_parsers[Bus.cam].vl["ACC"]["CRUISE_STATE_2"] == 1
      not_braking = self.can_parsers[Bus.main].vl["BRAKE"]["BRAKE_PRESSURE"] == 0
      self.acc_off_frames = self.acc_off_frames + 1 if self.long_active and acc_off and not_braking and not ret.standstill else 0
      ret.accFaulted |= self.acc_off_frames > MK4_ACC_OFF_FRAMES
    else:
      fault = self.lat_active and not self.isEPSobeying
      self.steer_fault_temporary_counter = self.steer_fault_temporary_counter + 1 if fault else 0
      ret.steerFaultTemporary |= self.steer_fault_temporary_counter > 100

    # openpilot's distance follows the dash's, which the wheel buttons move in the camera. selfdrived takes the buttons only
    # with openpilot longitudinal.
    if self.CP.openpilotLongitudinalControl:
      append_button_events(ret, self.distance_sync_events())
    return ret

  def distance_sync_events(self) -> list:
    """One distance button press and release at a time until openpilot's bars match the dash (1..4). On the MK4 gapAdjustCruise is
    one bar more and altButton2 one less. On the MK3 gapAdjustCruise cycles the 3 personalities, and 4 bars are shown as 3."""
    prev_button, self.distance_button = self.distance_button, 0
    mk4 = self.CP.carFingerprint == CAR.GWM_HAVAL_H6_MK4
    target = int(self.pcm_follow_distance) if mk4 else min(int(self.pcm_follow_distance), 3)
    # the dash is 0 while it has no distance, and leadDistanceBars until the first apply()
    out_of_sync = target > 0 and self.distance_bars > 0 and target != self.distance_bars
    if not prev_button and out_of_sync and (self.frame - self.last_distance_press_frame) >= self.DISTANCE_SYNC_INTERVAL:
      self.distance_button = 2 if mk4 and target < self.distance_bars else 1
      self.last_distance_press_frame = self.frame
    self.frame += 1
    return create_button_events(self.distance_button, prev_button, {1: ButtonType.gapAdjustCruise, 2: ButtonType.altButton2})

  @staticmethod
  def _get_params(ret: structs.CarParams, candidate, fingerprint, car_fw, alpha_long, is_release, docs) -> structs.CarParams:
    ret.brand = 'gwm'

    ret.safetyConfigs = [get_safety_config(structs.CarParams.SafetyModel.gwm)]

    ret.steerActuatorDelay = 0.3
    ret.steerLimitTimer = 0.4
    ret.steerAtStandstill = False

    ret.dashcamOnly = is_release  # the panda has this safety mode only in debug builds

    if candidate == CAR.GWM_HAVAL_H6_MK4:
      # the platform can be forced (FINGERPRINT env): never control a car without the MK4's own messages
      ret.dashcamOnly |= not docs and not MK4_ONLY_MSGS.issubset(fingerprint[0])

      ret.steerControlType = SteerControlType.angle
      # the EPS lags the command for less than a second at a time
      ret.steerLimitTimer = 1.0
      ret.steerActuatorDelay = 0.28
      ret.pcmCruise = False
      ret.safetyConfigs[-1].safetyParam |= GwmSafetyFlags.MK4.value
    else:
      ret.steerControlType = SteerControlType.torque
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
