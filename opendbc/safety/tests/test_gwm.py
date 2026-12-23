#!/usr/bin/env python3
import os
import random
import re
import unittest
import numpy as np

from opendbc.can.dbc import DBC
from opendbc.car import gen_empty_fingerprint, structs
from opendbc.car.gwm.values import CAR, GwmSafetyFlags
from opendbc.car.gwm.interface import CarInterface
from opendbc.car.lateral import AngleSteeringLimitsVM, get_max_angle_delta_vm, get_max_angle_vm
from opendbc.car.vehicle_model import VehicleModel
from opendbc.car.structs import CarParams
import opendbc.safety.tests.common as common
from opendbc.safety.tests.libsafety import libsafety_py
from opendbc.safety.tests.common import away_round

# GEAR_STALK_POSITION (0xC7 byte 1) as the lever sends it: each bit comes with its complement (route fa)
STALK_REST, STALK_GENTLE, STALK_DETENT, STALK_UP_GENTLE, STALK_UP_FURTHER = 0x0F, 0x4B, 0x5A, 0x2D, 0x3C
# BRAKE_OR_GAS_REQ (0x143 byte 9)
REQ_IDLE, REQ_GAS, REQ_BRAKE = 8, 12, 13

ButtonType = structs.CarState.ButtonEvent.Type


def round_angle_mk4(apply_angle, can_offset=0):
  # STEER_REQUEST: factor 0.1, offset -779.6 (mirrors test_tesla.round_angle)
  apply_angle_can = (apply_angle + 779.6) / 0.1 + can_offset
  rnd_offset = 1e-5 if apply_angle >= 0 else -1e-5
  return away_round(apply_angle_can + rnd_offset) * 0.1 - 779.6


class SafetyAngleParams:
  """Mirror of the panda-side vm angle limits (opendbc/safety/lateral.h steer_angle_cmd_checks_vm):
  ISO lateral accel/jerk plus the average-road-roll allowance. The car-side CarControllerParams is
  intentionally tighter (3.0 / 2.5), so the safety boundary must be tested with these values."""
  STEER_STEP = 2  # 50 Hz command rate at the 100 Hz control step
  ANGLE_LIMITS = AngleSteeringLimitsVM(360,
                                       MAX_LATERAL_ACCEL=3.0 + 9.81 * 0.06,
                                       MAX_LATERAL_JERK=3.0 + 9.81 * 0.06)


def acc_cmd_values(gas=0, brake=0, request=None):
  # ACC_CMD as openpilot sends it: gas and brake each with its own BRAKE_OR_GAS_REQ, the camera's idle one otherwise
  if request is None:
    request = REQ_BRAKE if brake else REQ_GAS if gas else REQ_IDLE
  return {"BRAKE_OR_GAS_REQ": request, "GAS_CMD": gas, "BRAKE_CMD": -brake}


opendbc = "gwm_haval_h6_mk3_generated"
dbc = DBC(opendbc)


def get_signal_range(signal):
  if signal.is_signed:
    # For signed: -(2^(bits-1)) a (2^(bits-1)-1)
    max_val = (2 ** (signal.size - 1)) - 1
    min_val = -(2 ** (signal.size - 1))
  else:
    # For unsigned: 0 a (2^bits - 1)
    max_val = (2 ** signal.size) - 1
    min_val = 0

  # Apply factor and offset
  physical_max = max_val * signal.factor + signal.offset
  physical_min = min_val * signal.factor + signal.offset

  return physical_min, physical_max


class TestGwmSafety(common.CarSafetyTest, common.MotorTorqueSteeringSafetyTest, common.LongitudinalGasBrakeSafetyTest):
  # steer, long, wheel touch, cancel, HUD, ACC cluster, set-speed click
  TX_MSGS = [[0x12B, 0], [0x143, 0], [0x147, 2], [0xA1, 2], [0x23D, 0], [0x2AB, 0], [0x254, 2]]
  RELAY_MALFUNCTION_ADDRS = {0: (0x12B, 0x143, 0x23D, 0x2AB), 2: (0x147,)}
  FWD_BLACKLISTED_ADDRS = {0: [0x147], 2: [0x12B, 0x143, 0x23D, 0x2AB]}

  MAX_RATE_UP = 4
  MAX_RATE_DOWN = 6
  MAX_TORQUE_LOOKUP = [0], [253]
  MAX_RT_DELTA = 100
  MAX_TORQUE_ERROR = 80
  TORQUE_MEAS_TOLERANCE = 1

  MIN_GAS = -10
  MAX_GAS = 4577
  MIN_POSSIBLE_GAS = -11
  MAX_POSSIBLE_GAS = 4600  # reasonably excessive limits, not signal max
  INACTIVE_GAS = 0

  MAX_BRAKE = 107
  MAX_POSSIBLE_BRAKE = 180

  DBC = opendbc
  SAFETY_MODEL = CarParams.SafetyModel.gwm
  SAFETY_PARAM = GwmSafetyFlags.LONG_CONTROL

  def _user_gas_msg(self, gas):
    values = {"GAS_POSITION": gas}
    return self.packer.make_can_msg_safety("CAR_OVERALL_SIGNALS2", 0, values)

  def _user_brake_msg(self, brake):
    values = {"PEDAL_BRAKE_PRESSED": brake}
    return self.packer.make_can_msg_safety("BRAKE2", 0, values)

  def _speed_msg(self, speed):
    values = {f"{pos}_WHEEL_SPEED": speed * 1.0 for pos in ["FRONT_LEFT", "FRONT_RIGHT", "REAR_LEFT", "REAR_RIGHT"]}
    return self.packer.make_can_msg_safety("WHEEL_SPEEDS", 0, values)

  def _pcm_status_msg(self, enable):
    values = {"AP_ENABLE_COMMAND": enable, "AP_CANCEL_COMMAND": not enable}
    return self.packer.make_can_msg_safety("STEER_AND_AP_STALK", 0, values)

  def test_main_cancel_button(self):
    self.safety.set_controls_allowed(True)
    self._rx(self.packer.make_can_msg_safety("STEER_AND_AP_STALK", 0, {"AP_CANCEL_COMMAND": 1}))
    self.assertFalse(self.safety.get_controls_allowed())

  def test_config_per_flag(self):
    # RX checks: 10 shared, + GEAR_STALK and GAS_PEDAL with OP_CRUISE (MK4). TX: 4 lateral msgs, + longitudinal,
    # ACC cluster and set-speed click with LONG_CONTROL (debug builds only; release panda builds never set it)
    long, op, angle = GwmSafetyFlags.LONG_CONTROL, GwmSafetyFlags.OP_CRUISE, GwmSafetyFlags.ANGLE_CONTROL
    for param, rx_len, tx_len in ((0, 10, 4), (long, 10, 7), (op | angle, 12, 4), (long | op | angle, 12, 7)):
      self.safety.set_safety_hooks(CarParams.SafetyModel.gwm, param)
      cfg = self.safety.safety_a.setup.current_safety_config
      self.assertEqual((rx_len, tx_len), (cfg.rx_checks_len, cfg.tx_msgs_len), f"{param=}")
      if not param & long:
        self.safety.set_controls_allowed(True)
        # each at its real length, so only the TX list can reject it (Neon review)
        for addr, bus, length in ((0x143, 0, 64), (0x2AB, 0, 64), (0x254, 2, 8)):
          self.assertFalse(self._tx(common.make_msg(bus, addr, length)), f"{param=} {addr=:#x}")

  def test_held_enable_does_not_re_engage(self):
    # MK3 arms on the rising edge of FURTHER_DOWN (bit 47) only: holding it after controls drop does not re-engage
    self._rx(self._pcm_status_msg(True))
    self.assertTrue(self.safety.get_controls_allowed())
    self.safety.set_controls_allowed(False)
    for _ in range(3):
      self._rx(self._pcm_status_msg(True))
      self.assertFalse(self.safety.get_controls_allowed())

  def test_brake_disarms_stock_cruise(self):
    # MK3 (no OP_CRUISE): a stalk frame seen with the brake pressed drops the ACC main latch, so releasing the brake
    # does not leave cruise armed
    self._rx(self._pcm_status_msg(True))
    self.assertTrue(self.safety.get_acc_main_on())
    self._rx(self._user_brake_msg(True))
    self._rx(self.packer.make_can_msg_safety("STEER_AND_AP_STALK", 0, {}))
    self.assertFalse(self.safety.get_acc_main_on())
    self._rx(self._user_brake_msg(False))
    self._rx(self.packer.make_can_msg_safety("STEER_AND_AP_STALK", 0, {}))
    self.assertFalse(self.safety.get_controls_allowed())

  def _torque_meas_msg(self, torque):
    # 11-bit signed signal clip to not produce errors on test
    torque_signal = dbc.name_to_msg["RX_STEER_RELATED"].sigs["B_RX_EPS_TORQUE"]
    min_torque, max_torque = get_signal_range(torque_signal)
    torque = max(min(torque, max_torque), min_torque)

    values = {"B_RX_EPS_TORQUE": torque}
    return self.packer.make_can_msg_safety("RX_STEER_RELATED", 0, values)

  def _torque_cmd_msg(self, torque, steer_req=1):
    # 10-bit signed signal clip to not produce errors on test
    torque_signal = dbc.name_to_msg["STEER_CMD"].sigs["TORQUE_CMD"]
    min_torque, max_torque = get_signal_range(torque_signal)
    torque = max(min(torque, max_torque), min_torque)

    values = {"STEER_REQUEST": steer_req, "TORQUE_CMD": torque}
    return self.packer.make_can_msg_safety("STEER_CMD", 0, values)

  def _send_brake_msg(self, brake):
    return self.packer.make_can_msg_safety("ACC_CMD", 0, acc_cmd_values(brake=brake))

  def _send_gas_msg(self, gas):
    return self.packer.make_can_msg_safety("ACC_CMD", 0, acc_cmd_values(gas=gas))

  def test_never_gas_and_brake_together(self):
    # 41 is the MK4's brake-released baseline (BRAKE_CMD -41), sent all along in gas mode
    self.safety.set_controls_allowed(True)
    for request in range(32):
      for gas in (self.MIN_GAS, 0, 1, 100, self.MAX_GAS):
        for brake in (-1, 0, 1, 41, 42, self.MAX_BRAKE, self.MAX_BRAKE + 1):
          if brake < 0 or brake > self.MAX_BRAKE:
            allowed = False
          elif request == REQ_GAS:
            allowed = brake <= 41
          elif request == REQ_BRAKE:
            allowed = gas == 0
          else:
            allowed = gas == 0 and brake == 0
          msg = self.packer.make_can_msg_safety("ACC_CMD", 0, acc_cmd_values(gas, brake, request))
          self.assertEqual(allowed, self._tx(msg), f"{request=} {gas=} {brake=}")

  def test_rx_hook(self):
    # speed
    self.assertTrue(self._rx(self._speed_msg(0)))
    # invalidate checksum
    msg = self._speed_msg(0)
    msg[0].data[0] = 0xFF
    self.assertFalse(self._rx(msg))

    # cruise
    self.assertTrue(self._rx(self._pcm_status_msg(0)))
    # invalidate checksum
    msg = self._pcm_status_msg(0)
    msg[0].data[0] = 0xFF
    self.assertFalse(self._rx(msg))

    # eps torque feedback (0x147 block B checksum)
    self.assertTrue(self._rx(self._torque_meas_msg(0)))
    msg = self._torque_meas_msg(0)
    msg[0].data[8] ^= 0xFF
    self.assertFalse(self._rx(msg))

    # gas (0x60 block B checksum)
    self.assertTrue(self._rx(self._user_gas_msg(0)))
    msg = self._user_gas_msg(0)
    msg[0].data[8] ^= 0xFF
    self.assertFalse(self._rx(msg))


class TestGwmOpCruiseSafety(common.SafetyTestBase):
  """MK4 owns its own cruise loop (pcmCruise=False): the panda arms controls on the DOWN detent of the
  stalk (msg 0xC7 GEAR_STALK, position 0x5A exactly), not the FURTHER_DOWN-only msg 161 bit47 that
  the MK3 path uses. Cancel (msg 161) still disarms; brake does not (MADS: keep lat). Uses the MK4 DBC + the OP_CRUISE flag."""

  TX_MSGS = None  # rx-only arm test; excludes this class from the cross-mode TX scan in common.py
  DBC = "gwm_haval_h6_mk4_generated"
  SAFETY_MODEL = CarParams.SafetyModel.gwm
  SAFETY_PARAM = GwmSafetyFlags.LONG_CONTROL | GwmSafetyFlags.OP_CRUISE

  def _gear_stalk_msg(self, detent):
    return self.packer.make_can_msg_safety("GEAR_STALK", 0, {"GEAR_STALK_POSITION": STALK_DETENT if detent else STALK_REST})

  def _stalk_msg(self, enable=0, cancel=0):
    values = {"AP_ENABLE_COMMAND": enable, "AP_CANCEL_COMMAND": cancel}
    return self.packer.make_can_msg_safety("STEER_AND_AP_STALK", 0, values)

  def test_brake_keeps_controls_only_in_op_cruise(self):
    # the core flag that keeps controls on the brake is set by OP_CRUISE and cleared by any mode change
    self.assertTrue(self.safety.safety_a.state.brake_keeps_controls)
    self.safety.set_safety_hooks(CarParams.SafetyModel.gwm, GwmSafetyFlags.LONG_CONTROL)
    self.assertFalse(self.safety.safety_a.state.brake_keeps_controls)
    self.safety.set_safety_hooks(CarParams.SafetyModel.gwm, GwmSafetyFlags.LONG_CONTROL | GwmSafetyFlags.OP_CRUISE)
    self.safety.set_safety_hooks(CarParams.SafetyModel.toyota, 0)
    self.assertFalse(self.safety.safety_a.state.brake_keeps_controls)

  def test_any_gas_pedal_press_counts(self):
    # MK4 reads the driver's pedal from 0xB5 GAS_PEDAL_USER: one raw count is pressed, zero is not
    for raw, pressed in ((0, False), (1, True), (255, True)):
      self._rx(self.packer.make_can_msg_safety("GAS_PEDAL", 0, {"GAS_PEDAL_USER": raw * 0.393700787}))
      self.assertEqual(pressed, self.safety.safety_a.state.gas_pressed, f"{raw=}")

  def test_the_detent_engages_and_a_gentle_down_does_not(self):
    self.assertFalse(self.safety.get_controls_allowed())
    self._rx(self._gear_stalk_msg(False))
    self._rx(self.packer.make_can_msg_safety("GEAR_STALK", 0, {"GEAR_STALK_POSITION": STALK_GENTLE}))
    self.assertFalse(self.safety.get_controls_allowed())
    self._rx(self._gear_stalk_msg(True))  # on to the detent: its rising edge
    self.assertTrue(self.safety.get_controls_allowed())

  def test_only_the_exact_detent_byte_engages(self):
    # Astra: 0xC7's CRC and counter go unchecked, so a byte with the DOWN and FURTHER bits but not their complements
    # (0x5B, 0x7A, ...) is no detent
    for position in range(256):
      self._reset_safety_hooks()
      self._rx(self._gear_stalk_msg(False))
      self._rx(self.packer.make_can_msg_safety("GEAR_STALK", 0, {"GEAR_STALK_POSITION": position}))
      self.assertEqual(position == STALK_DETENT, self.safety.get_controls_allowed(), f"{position=:#x}")

  def test_further_down_161_does_not_engage(self):
    # under op-cruise the legacy msg 161 bit47 (FURTHER_DOWN / AP_ENABLE) arm is disabled
    self.assertFalse(self.safety.get_controls_allowed())
    self._rx(self._stalk_msg(enable=1))
    self.assertFalse(self.safety.get_controls_allowed())

  def test_cancel_disengages(self):
    self._rx(self._gear_stalk_msg(True))
    self.assertTrue(self.safety.get_controls_allowed())
    self._rx(self._stalk_msg(cancel=1))
    self.assertFalse(self.safety.get_controls_allowed())

  def test_brake_keeps_controls(self):
    self._rx(self._gear_stalk_msg(True))
    self.assertTrue(self.safety.get_controls_allowed())
    self._rx(self.packer.make_can_msg_safety("BRAKE2", 0, {"PEDAL_BRAKE_PRESSED": 1}))
    # and a 0xA1 (STEER_AND_AP_STALK) frame without a cancel after it: op-cruise has no brake disarm on that path either
    self._rx(self._stalk_msg(enable=0, cancel=0))
    self.assertTrue(self.safety.get_controls_allowed())

  def test_brake_while_moving_keeps_controls(self):
    # stock exits controls on any brake while moving; MADS keeps steering, and brake_pressed_prev follows the real pedal
    speed = {f"{pos}_WHEEL_SPEED": 30. for pos in ("FRONT_LEFT", "FRONT_RIGHT", "REAR_LEFT", "REAR_RIGHT")}
    self._rx(self.packer.make_can_msg_safety("WHEEL_SPEEDS", 0, speed))
    self.assertTrue(self.safety.get_vehicle_moving())
    self._rx(self._gear_stalk_msg(True))
    for pressed in (1, 1, 0, 1):
      self._rx(self.packer.make_can_msg_safety("BRAKE2", 0, {"PEDAL_BRAKE_PRESSED": pressed}))
      self.assertEqual(bool(pressed), self.safety.get_brake_pressed_prev())
      self.assertTrue(self.safety.get_controls_allowed())

  def test_light_up_tap_disarms(self):
    # route 1b9: a light UP sets only GEAR_STALK.STALK_UP (no 0xA1 cancel); openpilot turns off on it, so must the panda
    self._rx(self._gear_stalk_msg(True))
    self.assertTrue(self.safety.get_controls_allowed())
    self._rx(self.packer.make_can_msg_safety("GEAR_STALK", 0, {"GEAR_STALK_POSITION": STALK_UP_GENTLE}))
    self.assertFalse(self.safety.get_controls_allowed())

  def test_up_and_down_together_disarm(self):
    # 0xC7's CRC and counter go unchecked: a corrupt frame with both bits set must not arm (cancel wins)
    self._rx(self._gear_stalk_msg(False))
    self._rx(self.packer.make_can_msg_safety("GEAR_STALK", 0, {"STALK_DOWN": 1, "STALK_UP": 1, "STALK_FURTHER": 1}))
    self.assertFalse(self.safety.get_controls_allowed())

  def test_no_engage_without_rising_edge(self):
    # a held detent (no rest in between) must not re-arm after a cancel
    self._rx(self._gear_stalk_msg(True))
    self.assertTrue(self.safety.get_controls_allowed())
    self._rx(self._stalk_msg(cancel=1))
    self.assertFalse(self.safety.get_controls_allowed())
    self._rx(self._gear_stalk_msg(True))  # still high, no rising edge -> stays disarmed
    self.assertFalse(self.safety.get_controls_allowed())

  def test_rearm_after_controls_dropped_without_cancel(self):
    # regression: controls_allowed can drop without a cancel press (heartbeat-engaged mismatch when
    # openpilot declines the gesture -- wrong gear or standstill -- an rx check failure, or relay
    # malfunction). The old acc_main_on latch stayed set, so no later stalk press could ever re-arm; op-cruise now arms
    # on each fresh detent edge instead.
    # Observed on route 000000fd--3227e9ca98: openpilot engaged for 1.4 s with controls_allowed=0.
    self._rx(self._gear_stalk_msg(True))
    self.assertTrue(self.safety.get_controls_allowed())

    self.safety.set_controls_allowed(False)  # something other than cancel disarmed us
    self._rx(self._gear_stalk_msg(False))    # driver lets the lever rest
    self.assertFalse(self.safety.get_controls_allowed())

    self._rx(self._gear_stalk_msg(True))     # a fresh detent edge must arm again
    self.assertTrue(self.safety.get_controls_allowed())

  def test_stale_latch_drop_does_not_arm_by_itself(self):
    # a lever resting after a controls drop never arms on its own: it still takes a fresh detent edge.
    self._rx(self._gear_stalk_msg(True))
    self.safety.set_controls_allowed(False)
    for _ in range(5):
      self._rx(self._gear_stalk_msg(False))
      self.assertFalse(self.safety.get_controls_allowed())

  def test_held_stalk_does_not_rearm_after_controls_dropped(self):
    # lever still held down when controls drop -> needs a release before it can arm again
    self._rx(self._gear_stalk_msg(True))
    self.assertTrue(self.safety.get_controls_allowed())
    self.safety.set_controls_allowed(False)
    for _ in range(5):
      self._rx(self._gear_stalk_msg(True))
      self.assertFalse(self.safety.get_controls_allowed())
    self._rx(self._gear_stalk_msg(False))
    self._rx(self._gear_stalk_msg(True))
    self.assertTrue(self.safety.get_controls_allowed())


class TestGwmEngageModes(common.SafetyTestBase):
  """Default and Flex engage modes (GwmEngageMode). Both: every pressed brake frame blocks active ACC until the next
  detent, and any UP ends controls. Default: the detent arms steering + ACC and the brake keeps steering. Flex: a gentle
  DOWN released short of the detent arms steering only (the brake keeps it), a detent arms steering + ACC and the brake
  exits controls."""

  TX_MSGS = None  # excluded from the cross-mode TX scan in common.py
  DBC = "gwm_haval_h6_mk4_generated"
  SAFETY_MODEL = CarParams.SafetyModel.gwm
  BASE = GwmSafetyFlags.LONG_CONTROL | GwmSafetyFlags.OP_CRUISE | GwmSafetyFlags.ANGLE_CONTROL
  SAFETY_PARAM = BASE

  def _set_mode(self, flex):
    self.safety.set_safety_hooks(CarParams.SafetyModel.gwm, self.BASE | (GwmSafetyFlags.FLEX_ENGAGE if flex else 0))
    self._rx(self._speed(10.))
    self._stalk()

  def _speed(self, speed):
    return self.packer.make_can_msg_safety("WHEEL_SPEEDS", 0, {f"{p}_WHEEL_SPEED": speed * 3.6 for p in
                                                               ("FRONT_LEFT", "FRONT_RIGHT", "REAR_LEFT", "REAR_RIGHT")})

  def _stalk(self, position=STALK_REST):
    self._rx(self.packer.make_can_msg_safety("GEAR_STALK", 0, {"GEAR_STALK_POSITION": position}))

  def _brake(self, pressed):
    self._rx(self.packer.make_can_msg_safety("BRAKE2", 0, {"PEDAL_BRAKE_PRESSED": int(pressed)}))

  def _acc_ok(self):
    return self._tx(self.packer.make_can_msg_safety("ACC_CMD", 0, acc_cmd_values(gas=100))) and \
           self._tx(self.packer.make_can_msg_safety("ACC_CMD", 0, acc_cmd_values(brake=10)))

  def _gentle_pull(self):
    self._stalk(STALK_GENTLE)
    self._stalk()

  def _detent_pull(self):
    self._stalk(STALK_GENTLE)
    self._stalk(STALK_DETENT)
    self._stalk(STALK_GENTLE)
    self._stalk()

  def test_flex_only_with_op_cruise(self):
    self.safety.set_safety_hooks(CarParams.SafetyModel.gwm, GwmSafetyFlags.LONG_CONTROL | GwmSafetyFlags.FLEX_ENGAGE)
    self.assertFalse(self.safety.safety_a.state.brake_keeps_controls)
    self._gentle_pull()
    self.assertFalse(self.safety.get_controls_allowed())

  def test_default_gentle_pull_arms_nothing(self):
    self._set_mode(False)
    self._gentle_pull()
    self.assertFalse(self.safety.get_controls_allowed())

  def test_default_brake_keeps_steering_blocks_acc(self):
    self._set_mode(False)
    self._detent_pull()
    self.assertTrue(self.safety.get_controls_allowed())
    self.assertTrue(self._acc_ok())
    self._brake(True)
    self.assertTrue(self.safety.get_controls_allowed())
    self.assertFalse(self._acc_ok())
    self._brake(False)
    self.assertTrue(self.safety.get_controls_allowed())
    self.assertFalse(self._acc_ok())
    self._detent_pull()
    self.assertTrue(self._acc_ok())

  def test_flex_gentle_pull_is_steering_only(self):
    self._set_mode(True)
    self._stalk(STALK_GENTLE)
    self.assertFalse(self.safety.get_controls_allowed())  # arms on the release, not the press
    self._stalk()
    self.assertTrue(self.safety.get_controls_allowed())
    self.assertFalse(self._acc_ok())
    for pressed in (1, 1, 0):
      self._brake(pressed)
      self.assertTrue(self.safety.get_controls_allowed())
      self.assertFalse(self._acc_ok())

  def test_flex_detent_brake_exits(self):
    self._set_mode(True)
    self._detent_pull()  # the release passes the gentle DOWN: still a detent pull
    self.assertTrue(self.safety.get_controls_allowed())
    self.assertTrue(self._acc_ok())
    self._brake(True)
    self.assertFalse(self.safety.get_controls_allowed())
    self._brake(False)
    self.assertFalse(self.safety.get_controls_allowed())
    self.assertFalse(self._acc_ok())

  def test_flex_gentle_after_detent_drops_acc(self):
    self._set_mode(True)
    self._detent_pull()
    self._gentle_pull()
    self.assertTrue(self.safety.get_controls_allowed())
    self.assertFalse(self._acc_ok())
    self._brake(True)
    self.assertTrue(self.safety.get_controls_allowed())

  def test_flex_detent_after_gentle_brake_exits(self):
    self._set_mode(True)
    self._gentle_pull()
    self._detent_pull()
    self.assertTrue(self._acc_ok())
    self._brake(True)
    self.assertFalse(self.safety.get_controls_allowed())

  def test_flex_gentle_pull_with_brake_down(self):
    # steering only arms with the brake down too, but never ACC
    self._set_mode(True)
    self._brake(True)
    self._gentle_pull()
    self.assertTrue(self.safety.get_controls_allowed())
    self._brake(False)
    self.assertFalse(self._acc_ok())

  def test_up_ends_everything_in_both_modes(self):
    for flex in (False, True):
      for pull in (self._gentle_pull, self._detent_pull):
        with self.subTest(flex=flex, pull=pull.__name__):
          self._set_mode(flex)
          pull()
          self.assertEqual(flex or pull == self._detent_pull, self.safety.get_controls_allowed())
          for up in (STALK_UP_GENTLE, STALK_UP_FURTHER):
            self._stalk(up)
            self.assertFalse(self.safety.get_controls_allowed())
            self._stalk()
            self.assertFalse(self.safety.get_controls_allowed())

  def test_gentle_then_up_arms_nothing(self):
    # GENTLE -> UP with no rest in between is no gentle release
    self._set_mode(True)
    self._stalk(STALK_GENTLE)
    self._stalk(STALK_UP_GENTLE)
    self._stalk()
    self.assertFalse(self.safety.get_controls_allowed())

  def test_unknown_bytes_arm_nothing(self):
    codes = (STALK_REST, STALK_GENTLE, STALK_DETENT, STALK_UP_GENTLE, STALK_UP_FURTHER)
    for position in range(256):
      if position in codes:
        continue
      self._set_mode(True)
      self._stalk(position)
      self._stalk()
      self.assertFalse(self.safety.get_controls_allowed(), f"{position=:#x}")

  def test_brake_always_blocks_acc(self):
    # both modes, every engagement: no active ACC with the pedal down
    for flex in (False, True):
      for pull in (self._gentle_pull, self._detent_pull):
        with self.subTest(flex=flex, pull=pull.__name__):
          self._set_mode(flex)
          pull()
          self._brake(True)
          self.safety.set_controls_allowed(True)  # whatever the controls state, the brake blocks ACC
          self.assertFalse(self._acc_ok())
          self._brake(False)

  def test_mode_change_resets_flex_state(self):
    self._set_mode(True)
    self._gentle_pull()
    self.assertTrue(self.safety.safety_a.state.brake_keeps_controls)
    self._set_mode(False)
    self.assertFalse(self.safety.safety_a.state.gwm_flex_lat_only)
    self.assertTrue(self.safety.safety_a.state.brake_keeps_controls)
    self.safety.set_safety_hooks(CarParams.SafetyModel.toyota, 0)
    self.assertFalse(self.safety.safety_a.state.brake_keeps_controls)


class TestGwmSafetyId(unittest.TestCase):
  def test_safety_ids_are_unique_and_match_the_enum(self):
    # SAFETY_GWM 39 sits outside ALLOW_DEBUG while upstream adds new ids inside it: a merge could bring a second 39
    # without a conflict, and the registry would return the first match
    with open(os.path.join(os.path.dirname(__file__), "..", "declarations.h")) as f:
      decl = f.read()
    ids = re.findall(r"^#define (SAFETY_[A-Z0-9_]+) (\d+)U", decl, re.MULTILINE)
    values = [int(v) for _, v in ids]
    self.assertEqual(len(values), len(set(values)), ids)
    self.assertEqual(dict(ids)["SAFETY_GWM"], str(int(CarParams.SafetyModel.gwm)))


class GestureModel:
  """openpilot's side of the stalk for the differential test: the real CarInterface (the length filter, carstate's
  per-step gestures, brake and cancel) on the same frames, then once per card step selfdrived's MADS rules on its
  button events and brake (openpilot mads_h6.H6Mads.update, mirrored here: opendbc cannot import openpilot)."""

  def __init__(self):
    CP = CarInterface.get_params(CAR.GWM_HAVAL_H6_MK4, gen_empty_fingerprint(), [], True, False, False)
    self.CI = CarInterface(CP)
    self.t = 0
    self.frames: list = []
    self.enabled = False
    self.long = False
    self.brake = False
    self.end_step()  # the parsers subscribe on their first read

  def frame(self, address, dat):
    self.frames.append((address, bytes(dat), 0))

  def end_step(self):
    self.t += 10_000_000
    CS = self.CI.update([(self.t, self.frames)])
    self.frames = []
    # capnp enums compare with == but do not hash: no sets
    acc_press = any(b.pressed and b.type == ButtonType.setCruise for b in CS.buttonEvents)
    lat_press = any(b.pressed and b.type == ButtonType.lkas for b in CS.buttonEvents)
    cancel = any(b.type == ButtonType.cancel for b in CS.buttonEvents)  # selfdrived: either edge disengages
    self.brake = CS.brakePressed
    if self.brake:
      self.long = False  # MADS: the brake ends ACC, steering stays
    if (acc_press or lat_press) and not cancel:
      self.enabled = True
      self.long = acc_press and not self.brake  # lkas, or braking: steering only
    if cancel:
      self.enabled = False
    if not self.enabled:
      self.long = False

  @property
  def acc(self):
    return self.enabled and self.long and not self.brake


class TestGwmMk4AngleSafety(common.AngleSteeringSafetyTest):
  """MK4 (angle control): the panda validates the 14-bit STEER_CMD angle with
  steer_angle_cmd_checks_vm (lateral accel/jerk limits via the vehicle model, Tesla-style)."""

  TX_MSGS = None  # angle-focused test class; excluded from the cross-mode TX scan in common.py

  mk4 = "gwm_haval_h6_mk4_generated"

  STEER_ANGLE_MAX = 360  # deg, matches gwm.h max_angle 3600 (0.1 deg units)
  DEG_TO_CAN = 10

  # vehicle-model path (like Tesla): no v1 rate lookups, the tests that use them are overridden below

  LATERAL_FREQUENCY = 50  # Hz

  cnt_angle_cmd = 0

  DBC = "gwm_haval_h6_mk4_generated"
  SAFETY_MODEL = CarParams.SafetyModel.gwm
  SAFETY_PARAM = GwmSafetyFlags.LONG_CONTROL | GwmSafetyFlags.OP_CRUISE | GwmSafetyFlags.ANGLE_CONTROL

  def setUp(self):
    super().setUp()
    self.VM = VehicleModel(CarInterface.get_non_essential_params(CAR.GWM_HAVAL_H6_MK4))
    # engaged steering only, as on the car: the detent reached with the brake down (MADS)
    self._rx(self.packer.make_can_msg_safety("GEAR_STALK", 0, {"GEAR_STALK_POSITION": STALK_REST}))
    self._rx(self.packer.make_can_msg_safety("BRAKE2", 0, {"PEDAL_BRAKE_PRESSED": 1}))
    self._rx(self.packer.make_can_msg_safety("GEAR_STALK", 0, {"GEAR_STALK_POSITION": STALK_DETENT}))
    self._rx(self.packer.make_can_msg_safety("BRAKE2", 0, {"PEDAL_BRAKE_PRESSED": 0}))

  def _speed_msg(self, speed):
    # wheel speed signal is kph (factor 0.05924739); tests pass m/s
    values = {f"{pos}_WHEEL_SPEED": speed * 3.6 for pos in ["FRONT_LEFT", "FRONT_RIGHT", "REAR_LEFT", "REAR_RIGHT"]}
    return self.packer.make_can_msg_safety("WHEEL_SPEEDS", 0, values)

  def _angle_cmd_msg(self, angle: float, enabled: bool, increment_timer: bool = True, enable_byte: int | None = None, cfg: int | None = None):
    values = {"STEER_REQUEST": angle,
              "EPS_LKAS_ANGLE_ENABLE": enable_byte if enable_byte is not None else 0x3F if enabled else 0x1F,
              "EPS_LKAS_ANGLE_CFG": cfg if cfg is not None else 0xE5 if enabled else 0x81}
    if increment_timer:
      self.safety.set_timer(self.cnt_angle_cmd * int(1e6 / self.LATERAL_FREQUENCY))
      self.__class__.cnt_angle_cmd += 1
    return self.packer.make_can_msg_safety("STEER_CMD", 0, values)

  def _angle_meas_msg(self, angle: float):
    values = {"STEERING_ANGLE": abs(angle), "STEERING_DIRECTION": 1 if angle < 0 else 0}
    return self.packer.make_can_msg_safety("STEER_AND_AP_STALK", 0, values)

  def test_angle_cmd_when_enabled(self):
    # lateral accel and jerk are properly tested below (vm limits, like Tesla).
    # NOTE: steer_angle_cmd_checks_vm does NOT enforce limits.max_angle in the active path
    # (upstream semantics, same as Tesla): the ISO lateral-accel limit is the effective cap,
    # and at the 1 m/s fudged-speed floor it sits above 360 deg (parking needs near-full lock).
    pass

  def test_lateral_accel_limit(self):
    # commanded angle must stay under the vm lateral-accel limit for the measured speed
    for speed in np.linspace(1., 40., 20):
      speed = float(speed)
      for sign in (-1, 1):
        self.safety.set_controls_allowed(True)
        self._reset_speed_measurement(speed + 1)  # the panda fudges measured speed down by 1

        # comfortably at the limit -> allowed (2 CAN units of margin for speed quantization)
        max_angle = round_angle_mk4(get_max_angle_vm(speed, self.VM, SafetyAngleParams), -2) * sign
        max_angle = float(np.clip(max_angle, -self.STEER_ANGLE_MAX, self.STEER_ANGLE_MAX))
        self.safety.set_desired_angle_last(round(max_angle * self.DEG_TO_CAN))
        self.assertTrue(self._tx(self._angle_cmd_msg(max_angle, True)))

        # above the limit -> blocked (unless the vm limit exceeds the 360 deg hard cap at low speed)
        above_raw = round_angle_mk4(get_max_angle_vm(speed, self.VM, SafetyAngleParams), 4) * sign
        above = float(np.clip(above_raw, -self.STEER_ANGLE_MAX, self.STEER_ANGLE_MAX))
        should_tx = abs(above_raw) >= self.STEER_ANGLE_MAX
        self.safety.set_desired_angle_last(round(above * self.DEG_TO_CAN))
        self.assertEqual(should_tx, self._tx(self._angle_cmd_msg(above, True)))

  def test_lateral_jerk_limit(self):
    # per-frame angle delta must stay under the vm lateral-jerk limit for the measured speed
    for speed in np.linspace(5., 40., 15):
      speed = float(speed)
      for sign in (-1, 1):
        self.safety.set_controls_allowed(True)
        self._reset_speed_measurement(speed + 1)
        self._tx(self._angle_cmd_msg(0, True))

        # within the per-frame delta -> allowed
        max_delta = round_angle_mk4(get_max_angle_delta_vm(speed, self.VM, SafetyAngleParams), -2) * sign
        self.assertTrue(self._tx(self._angle_cmd_msg(max_delta, True)))
        self.assertTrue(self._tx(self._angle_cmd_msg(0, True)))

        # above the per-frame delta -> blocked
        over_delta = round_angle_mk4(get_max_angle_delta_vm(speed, self.VM, SafetyAngleParams), 4) * sign
        self.assertFalse(self._tx(self._angle_cmd_msg(over_delta, True)))
        # recover
        self.assertTrue(self._tx(self._angle_cmd_msg(0, True)))

  def test_no_angle_control_when_disallowed(self):
    # the EPS angle-enable pair must never be commanded active while controls are not allowed
    self.safety.set_controls_allowed(False)
    self._reset_angle_measurement(0)
    self.assertFalse(self._tx(self._angle_cmd_msg(0, True)))
    # passthrough idle frame (enable low, angle at measured wheel) is fine
    self.assertTrue(self._tx(self._angle_cmd_msg(0, False)))

  def test_angle_enable_and_authority_bytes(self):
    # only the two states the EPS knows: active (0x3F) with authority 0x81-0xE5, idle (0x1F) with 0x81
    self._reset_angle_measurement(0)
    self._reset_speed_measurement(10.0)
    for allowed in (True, False):
      self.safety.set_controls_allowed(allowed)
      for value in range(256):
        self.assertEqual(value == 0x1F or (allowed and value == 0x3F),
                         self._tx(self._angle_cmd_msg(0, False, enable_byte=value)), f"{allowed=} enable={value:#x}")
        self.assertEqual(allowed and 0x81 <= value <= 0xE5, self._tx(self._angle_cmd_msg(0, True, cfg=value)), f"{allowed=} cfg={value:#x}")
        self.assertEqual(value == 0x81, self._tx(self._angle_cmd_msg(0, False, cfg=value)), f"{allowed=} idle cfg={value:#x}")

  def test_steer_tx_while_brake(self):
    # OP_CRUISE: brake must not drop controls_allowed, and angle TX must still pass.
    self.assertTrue(self.safety.get_controls_allowed())
    self._rx(self.packer.make_can_msg_safety("BRAKE2", 0, {"PEDAL_BRAKE_PRESSED": 1}))
    self._rx(self.packer.make_can_msg_safety("STEER_AND_AP_STALK", 0, {"AP_CANCEL_COMMAND": 0}))
    self.assertTrue(self.safety.get_controls_allowed())
    self._reset_speed_measurement(10.0)
    self._reset_angle_measurement(0)
    self.assertTrue(self._tx(self._angle_cmd_msg(0, True)))

  def _acc_cmd_msg(self, gas=0, brake=0):
    return self.packer.make_can_msg_safety("ACC_CMD", 0, acc_cmd_values(gas, brake))

  def test_active_long_blocked_while_brake(self):
    self.assertTrue(self.safety.get_controls_allowed())
    self._rx(self.packer.make_can_msg_safety("BRAKE2", 0, {"PEDAL_BRAKE_PRESSED": 1}))
    self._rx(self.packer.make_can_msg_safety("STEER_AND_AP_STALK", 0, {"AP_CANCEL_COMMAND": 0}))
    self.assertTrue(self.safety.get_controls_allowed())
    self.assertTrue(self._tx(self._acc_cmd_msg(0, 0)))
    self.assertFalse(self._tx(self._acc_cmd_msg(100, 0)))
    self.assertFalse(self._tx(self._acc_cmd_msg(0, 10)))

  def _brake(self, pressed):
    self._rx(self.packer.make_can_msg_safety("BRAKE2", 0, {"PEDAL_BRAKE_PRESSED": int(pressed)}))

  def _stalk(self, position=STALK_REST):
    self._rx(self.packer.make_can_msg_safety("GEAR_STALK", 0, {"GEAR_STALK_POSITION": position}))

  def _detent(self, release_first=True, speed=10.):
    # carstate engages ACC only on a pull moving throughout (the panda does not check it)
    self._rx(self._speed_msg(speed))
    if release_first:
      self._stalk()
    self._stalk(STALK_DETENT)

  def test_active_long_blocked_after_brake_until_detent(self):
    # MADS: the brake ends ACC and keeps steering; only the detent brings ACC back, so the panda must not accept
    # active longitudinal again just because the pedal came up
    self._brake(True)
    self._brake(False)
    self.assertTrue(self.safety.get_controls_allowed())
    self.assertTrue(self._tx(self._acc_cmd_msg(0, 0)))
    self.assertFalse(self._tx(self._acc_cmd_msg(100, 0)))
    self.assertFalse(self._tx(self._acc_cmd_msg(0, 10)))
    self._detent()
    self.assertTrue(self._tx(self._acc_cmd_msg(100, 0)))
    self.assertTrue(self._tx(self._acc_cmd_msg(0, 10)))

  def test_brake_held_through_detent_stays_blocked(self):
    # selfdrived: a detent with the brake down engages steering only (H6Mads.update), until the next detent
    self._brake(True)
    self._detent()
    self._brake(False)
    self.assertFalse(self._tx(self._acc_cmd_msg(100, 0)))
    self._detent()
    self.assertTrue(self._tx(self._acc_cmd_msg(100, 0)))

  def test_detent_held_past_the_brake_release_stays_blocked(self):
    # a ~200 ms detent spans several 0xC7 frames; selfdrived saw the setCruise edge with the brake down (lat-only)
    self._brake(True)
    self._detent()
    self._brake(False)
    self._detent(release_first=False)
    self.assertFalse(self._tx(self._acc_cmd_msg(100, 0)))
    self._detent()
    self.assertTrue(self._tx(self._acc_cmd_msg(100, 0)))

  def test_a_byte_the_lever_never_sends_is_no_release(self):
    # Astra (round 4 confirmation): setUp's detent with the brake down, held past the release, then [5B] [5A] made the
    # second 5A a fresh edge with the brake up (ACC). A byte the lever never sends changes nothing but UP; any of its own
    # codes but the detent is a release, so the next detent is a fresh edge (5A 4B 5A: two detents)
    codes = (STALK_REST, STALK_GENTLE, STALK_DETENT, STALK_UP_GENTLE, STALK_UP_FURTHER)
    for position in range(256):
      with self.subTest(position=hex(position)):
        self.setUp()
        self.assertFalse(self._tx(self._acc_cmd_msg(100, 0)))
        self._stalk(position)
        self._stalk(STALK_DETENT)
        self.assertEqual(position in codes and position != STALK_DETENT, self._tx(self._acc_cmd_msg(100, 0)))

  def test_further_up_cancel_and_a_gentle_down_engage_nothing(self):
    # FURTHER_UP sets STALK_FURTHER too, but it is no detent; after it, a gentle DOWN engages nothing either
    self._stalk(STALK_UP_FURTHER)
    self.assertFalse(self.safety.get_controls_allowed())
    self._stalk()
    self._stalk(STALK_GENTLE)
    self.assertFalse(self.safety.get_controls_allowed())
    self.assertFalse(self._tx(self._acc_cmd_msg(100, 0)))

  def test_steering_only_engage_never_authorizes_acc(self):
    # the detent with the brake down (setUp) arms steering only: no active ACC before a detent with the brake up, whatever selfdrived
    # sends (Astra review: an ACC authorization of its own, not controls_allowed)
    self.assertTrue(self.safety.get_controls_allowed())
    self.assertTrue(self._tx(self._acc_cmd_msg(0, 0)))
    self.assertFalse(self._tx(self._acc_cmd_msg(100, 0)))
    self.assertFalse(self._tx(self._acc_cmd_msg(0, 10)))
    self._detent()
    self.assertTrue(self._tx(self._acc_cmd_msg(100, 0)))
    self.assertTrue(self._tx(self._acc_cmd_msg(0, 10)))

  def test_speed_is_a_carstate_rule_and_a_gentle_down_is_nothing(self):
    # minimal D (council): the panda keeps the coarse rules and carstate's are narrower (mk4_stalk). A detent at a stop:
    # carstate does not engage, so the panda need not block it. A gentle DOWN changes nothing on either side
    self._detent(speed=0.)
    self.assertTrue(self._tx(self._acc_cmd_msg(100, 0)))
    self._stalk()
    self._rx(self._speed_msg(10.))
    self._stalk(STALK_GENTLE)
    self._stalk()
    self.assertTrue(self.safety.get_controls_allowed())
    self.assertTrue(self._tx(self._acc_cmd_msg(100, 0)))

  def test_a_detent_edge_arms_controls_too(self):
    # Fable / Neon: a gentle DOWN held through a controls drop (heartbeat, cancel), then pulled on to the detent, is a
    # fresh detent for carstate: the panda must arm and authorize on it, with no rest before it
    self._detent()
    self._stalk(STALK_GENTLE)
    self.safety.set_controls_allowed(False)
    self._stalk(STALK_GENTLE)
    self.assertFalse(self.safety.get_controls_allowed())
    self._stalk(STALK_DETENT)
    self.assertTrue(self.safety.get_controls_allowed())
    self.assertTrue(self._tx(self._acc_cmd_msg(100, 0)))

  def test_every_engage_edge_resets_the_heartbeat_count(self):
    # Fable: a re-press while controls are still allowed (openpilot refused the first pull) is still an engagement
    self.safety.safety_heartbeat(False)
    for _ in range(2):
      self.safety.safety_heartbeat_check()
    self.assertEqual(2, self.safety.safety_a.state.heartbeat_engaged_mismatches)
    for frames in ((STALK_REST, STALK_DETENT), (STALK_GENTLE, STALK_DETENT)):
      self.safety.safety_heartbeat_check()
      for position in frames:
        self._stalk(position)
      self.assertEqual(0, self.safety.safety_a.state.heartbeat_engaged_mismatches)
      self.assertTrue(self.safety.get_controls_allowed())

  def test_acc_authorized_before_a_stop_holds_through_stop_and_go(self):
    self._detent()
    self._rx(self._speed_msg(0.))
    self.assertTrue(self._tx(self._acc_cmd_msg(0, 10)))
    self._rx(self._speed_msg(5.))
    self.assertTrue(self._tx(self._acc_cmd_msg(100, 0)))

  def _send(self, model, name, values):
    # one packing for both layers (the packer advances counters): the same bytes, in the same order
    addr, dat, _ = self.packer.make_can_msg(name, 0, values)
    self._rx(libsafety_py.make_CANPacket(addr, 0, dat))
    model.frame(addr, bytes(dat))

  def _gesture_campaign(self, seeds=40, steps=250):
    # random stalk / brake / cancel / speed / gear sequences (any order, any stalk byte, wrong-length frames too),
    # split into random card steps, into the panda and into openpilot (real CarInterface + MADS): openpilot's rules are
    # narrower, so it never has ACC the panda blocks, nor is engaged with the panda's controls off
    wheels = ("FRONT_LEFT", "FRONT_RIGHT", "REAR_LEFT", "REAR_RIGHT")
    for seed in range(seeds):
      rng = random.Random(seed)
      hb_phase = rng.randrange(100)
      self._reset_safety_hooks()
      model = GestureModel()
      for _ in range(3):
        self._send(model, "DRIVE_GEAR", {"DRIVE_MODE_GEAR_REAL": 1})
        self._send(model, "WHEEL_SPEEDS", {f"{w}_WHEEL_SPEED": 36. for w in wheels})
        self._send(model, "GEAR_STALK", {})
        model.end_step()
      for step in range(steps):
        # a card step drains 0-5 frames (a stalled card more), in bus order
        for _ in range(rng.choice((0, 1, 1, 1, 2, 3, 5))):
          kind = rng.choice(("stalk", "stalk", "stalk", "brake", "speed", "cancel", "short", "gear"))
          if kind == "stalk":
            # the lever's codes, and now and then any byte (0xC7's CRC goes unchecked)
            position = rng.choice((STALK_REST, STALK_GENTLE, STALK_DETENT, STALK_DETENT, STALK_UP_GENTLE, STALK_UP_FURTHER))
            self._send(model, "GEAR_STALK", {"GEAR_STALK_POSITION": position if rng.random() < 0.9 else rng.randrange(256)})
          elif kind == "brake":
            self._send(model, "BRAKE2", {"PEDAL_BRAKE_PRESSED": int(rng.random() < 0.5)})
          elif kind == "cancel":
            self._send(model, "STEER_AND_AP_STALK", {"AP_CANCEL_COMMAND": int(rng.random() < 0.2)})
          elif kind == "short":
            # a frame the panda ignores for its length: the stalk with random bits, or the brake / cancel / speed / gas
            addr, n = rng.choice(((0xC7, 4), (0xC7, 16), (0x120, 8), (0xA1, 4), (0x13B, 8), (0xB5, 8)))
            dat = bytes(rng.randrange(256) for _ in range(n))
            self._rx(libsafety_py.make_CANPacket(addr, 0, dat))
            model.frame(addr, dat)
          elif kind == "gear":
            self._send(model, "DRIVE_GEAR", {"DRIVE_MODE_GEAR_REAL": rng.choice((1, 1, 2))})
          else:
            self._send(model, "WHEEL_SPEEDS", {f"{w}_WHEEL_SPEED": rng.choice((0., 1.4, 1.8, 1.9, 3.6, 36.)) for w in wheels})
        model.end_step()
        # openpilot's heartbeat at pandad's 10 Hz, checked at the panda's 1 Hz tick (3 misses: 2-3 s). Not here, by design
        # (the mk4_stalk residue): a bad-CRC frame, or a pull held over that, drops the panda's controls but not openpilot's
        if (step + hb_phase) % 10 == 0:
          self.safety.safety_heartbeat(model.enabled)
        if (step + hb_phase) % 100 == 0:
          self.safety.safety_heartbeat_check()
        panda_acc = self._tx(self._acc_cmd_msg(100, 0))
        # the unsafe direction: openpilot believes ACC is on while the panda drops every gas and brake frame. The
        # panda may be the more permissive one (a detent at a stop or out of D, a brake released inside the
        # detent's step), never the reverse
        self.assertFalse(model.acc and not panda_acc, f"openpilot ACC on, panda blocking: {seed=} {step=}")
        self.assertFalse(model.enabled and not self.safety.get_controls_allowed(), f"engaged, panda off: {seed=} {step=}")

  def test_gestures_agree_with_carstate(self):
    # Fable cleanup review + council: the panda's ACC authorization and openpilot's gestures, frame by frame
    self._gesture_campaign()

  def test_active_long_blocked_while_mk4_gas(self):
    # MK4's pedal is GAS_PEDAL_USER (0xB5); 0x60 GAS_POSITION stays 0 on this car
    self._detent()
    self.assertTrue(self._tx(self._acc_cmd_msg(100, 0)))
    for _ in range(2):
      self._rx(self.packer.make_can_msg_safety("GAS_PEDAL", 0, {"GAS_PEDAL_USER": 10}))
    self.assertTrue(self.safety.get_controls_allowed())
    self.assertTrue(self._tx(self._acc_cmd_msg(0, 0)))
    self.assertFalse(self._tx(self._acc_cmd_msg(100, 0)))
    # the MK3 gas message keeps arriving at 0 on the MK4 and must not clear the pedal
    self._rx(self.packer.make_can_msg_safety("CAR_OVERALL_SIGNALS2", 0, {"GAS_POSITION": 0}))
    self.assertFalse(self._tx(self._acc_cmd_msg(100, 0)))
    for _ in range(2):
      self._rx(self.packer.make_can_msg_safety("GAS_PEDAL", 0, {"GAS_PEDAL_USER": 0}))
    self.assertTrue(self._tx(self._acc_cmd_msg(100, 0)))


class TestGwmMk4TxSafety(common.SafetyTest):
  """TX whitelist / forwarding / relay-malfunction checks under the full MK4 flag set
  (LONG_CONTROL | OP_CRUISE | ANGLE_CONTROL). The whitelist and fwd config are flag-independent
  in gwm_init, but only this class proves the flags don't widen them; the cruise/steering
  semantics that DO change per flag are covered by the focused classes above."""

  # steer, long, wheel touch, cancel, HUD, ACC cluster, set-speed click
  TX_MSGS = [[0x12B, 0], [0x143, 0], [0x147, 2], [0xA1, 2], [0x23D, 0], [0x2AB, 0], [0x254, 2]]
  RELAY_MALFUNCTION_ADDRS = {0: (0x12B, 0x143, 0x23D, 0x2AB), 2: (0x147,)}
  FWD_BLACKLISTED_ADDRS = {0: [0x147], 2: [0x12B, 0x143, 0x23D, 0x2AB]}

  SAFETY_MODEL = CarParams.SafetyModel.gwm
  SAFETY_PARAM = GwmSafetyFlags.LONG_CONTROL | GwmSafetyFlags.OP_CRUISE | GwmSafetyFlags.ANGLE_CONTROL

  # attr-only tests from CarSafetyTest (this class skips the rest of that suite, which needs
  # the per-platform message builders and flag-dependent cruise semantics); the RX ones run on the 12-entry MK4 table
  DBC = "gwm_haval_h6_mk4_generated"
  RX_QUALITY_FLAGS = common.CarSafetyTest.RX_QUALITY_FLAGS
  test_relay_malfunction = common.CarSafetyTest.test_relay_malfunction
  _rx_check_msg = common.CarSafetyTest._rx_check_msg
  _rx_check_builders = common.CarSafetyTest._rx_check_builders
  _rx_invalid = common.CarSafetyTest._rx_invalid
  _raw_msg = common.CarSafetyTest._raw_msg
  test_rx_checksum = common.CarSafetyTest.test_rx_checksum
  test_rx_reads_only_signal_bits = common.CarSafetyTest.test_rx_reads_only_signal_bits
  test_rx_counter = common.CarSafetyTest.test_rx_counter
  test_rx_quality_flag = common.CarSafetyTest.test_rx_quality_flag
  test_rx_lagging = common.CarSafetyTest.test_rx_lagging

  def _click(self, byte2=0x10, other=0, bus=2):
    dat = bytearray(8)
    dat[2] = byte2
    dat[5] = other
    return common.make_msg(bus, 0x254, 8, dat=bytes(dat))

  def test_speed_up_click_only_while_controls_allowed(self):
    for allowed in (False, True):
      self.safety.set_controls_allowed(allowed)
      self.assertEqual(allowed, self._tx(self._click()))

  def test_only_the_up_click_is_allowed(self):
    self.safety.set_controls_allowed(True)
    self.assertFalse(self._tx(self._click(byte2=0x01)))  # decrease
    self.assertFalse(self._tx(self._click(byte2=0x11)))  # increase + decrease
    self.assertFalse(self._tx(self._click(other=0x01)))  # anything else in the frame
    self.assertFalse(self._tx(self._click(bus=0)))       # never to the car side

  def test_click_reads_only_its_8_bytes(self):
    # 0x254 is 8 bytes: whatever the packet holds past them does not change the verdict
    self.safety.set_controls_allowed(True)
    dat = bytes([0, 0, 0x10, 0, 0, 0, 0, 0])
    self.assertTrue(self._tx(libsafety_py.make_CANPacket(0x254, 2, dat, 0xFF)))


if __name__ == "__main__":
  unittest.main()
