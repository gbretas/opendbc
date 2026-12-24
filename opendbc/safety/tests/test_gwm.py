#!/usr/bin/env python3
import itertools
import random
import unittest
import numpy as np

from opendbc.can.dbc import DBC
from opendbc.car import gen_empty_fingerprint, structs
from opendbc.car.gwm.gwmcan import GWM_MK4_RX_COUNTER, CanBus, create_longitudinal_command_mk4
from opendbc.car.gwm.values import CAR, GwmSafetyFlags
from opendbc.car.gwm.interface import CarInterface
from opendbc.car.gwm.mk4_lat_latch import Mk4LatLatch
from opendbc.car.lateral import AngleSteeringLimitsVM, get_max_angle_delta_vm, get_max_angle_vm
from opendbc.car.vehicle_model import VehicleModel
from opendbc.car.structs import CarParams
import opendbc.safety.tests.common as common
from opendbc.safety.tests.libsafety import libsafety_py
from opendbc.safety.tests.common import away_round

# GEAR_STALK_POSITION (0xC7 byte 1) as the lever sends it: each bit comes with its complement
STALK_REST, STALK_GENTLE, STALK_DETENT, STALK_UP_GENTLE, STALK_UP_FURTHER = 0x0F, 0x4B, 0x5A, 0x2D, 0x3C
MK4_BRAKES = (("BRAKE2", "PEDAL_BRAKE_PRESSED"), ("GAS_PEDAL", "BRAKE_PRESSED"))
# BRAKE_OR_GAS_REQ (0x143 byte 9)
REQ_IDLE, REQ_GAS, REQ_BRAKE, REQ_HOLD = 8, 12, 13, 25
# BRAKE_GAS_STATE and BRAKE_GAS_STATE_2, MK4
STATE_DRIVE, STATE_REGEN = (0x80000, 0x1FFFE), (0, 0x1FFFC)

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


def wheel_speeds(packer, kph):
  # both blocks count together
  return {f"{pos}_WHEEL_SPEED": kph for pos in ("FRONT_LEFT", "FRONT_RIGHT", "REAR_LEFT", "REAR_RIGHT")} | {"REAR_COUNTER": packer.counters.get(0x13B, 0)}


def acc_cmd_values(gas=0, brake=0, request=None, released=0):
  # ACC_CMD as openpilot sends it: gas and brake each with its own BRAKE_OR_GAS_REQ, the camera's idle one otherwise.
  # released: BRAKE_CMD while not braking, 0 on the MK3 and -41 on the MK4
  if request is None:
    request = REQ_BRAKE if brake else REQ_GAS if gas else REQ_IDLE
  return {"BRAKE_OR_GAS_REQ": request, "GAS_CMD": gas, "BRAKE_CMD": released - brake}


def mk4_acc_cmd_values(gas=0, brake=0, request=None, state=STATE_REGEN):
  return acc_cmd_values(gas, brake, request, released=-41) | {"BRAKE_GAS_STATE": state[0], "BRAKE_GAS_STATE_2": state[1]}


def check_requests(test, gas_msg, values, standstill):
  # with neither gas nor brake: the camera's own requests, and the standstill bit, are actuation too
  for allowed, gas_pressed in ((True, False), (True, True), (False, False)):
    test.safety.set_controls_allowed(allowed)
    for _ in range(2):
      test._rx(gas_msg(int(gas_pressed)))
    for request in range(32):
      for hold in (0, 1):
        ok = (request not in (REQ_GAS, REQ_BRAKE, REQ_HOLD) or (allowed and not gas_pressed)) and (not hold or request in (REQ_BRAKE, REQ_HOLD))
        msg = test.packer.make_can_msg_safety("ACC_CMD", 0, values(request=request) | {standstill: hold})
        test.assertEqual(ok, test._tx(msg), f"{allowed=} {gas_pressed=} {request=} {hold=}")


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
  # steer, long, wheel touch, cancel, HUD. The camera's 0x2AB has to reach the cluster: openpilot does not send it on the MK3
  TX_MSGS = [[0x12B, 0], [0x143, 0], [0x147, 2], [0xA1, 2], [0x23D, 0]]
  RELAY_MALFUNCTION_ADDRS = {0: (0x12B, 0x143, 0x23D), 2: (0x147,)}
  FWD_BLACKLISTED_ADDRS = {0: [0x147], 2: [0x12B, 0x143, 0x23D]}

  MAX_RATE_UP = 4
  MAX_RATE_DOWN = 6
  MAX_TORQUE_LOOKUP = [0], [253]
  MAX_RT_DELTA = 100
  MAX_TORQUE_ERROR = 80
  TORQUE_MEAS_TOLERANCE = 1

  MIN_GAS = 0
  MAX_GAS = 4577
  MIN_POSSIBLE_GAS = -10
  MAX_POSSIBLE_GAS = 4600  # reasonably excessive limits, not signal max
  INACTIVE_GAS = 0

  MAX_BRAKE = 107
  MAX_POSSIBLE_BRAKE = 180

  DBC = opendbc
  SAFETY_MODEL = CarParams.SafetyModel.gwm
  SAFETY_PARAM = GwmSafetyFlags.LONG_CONTROL

  def _rx_check_msg(self, addr, bus, values=None):
    rear = {"REAR_COUNTER": self.packer.counters.get(addr, 0)} if addr == 0x13B else {}
    return common.CarSafetyTest._rx_check_msg(self, addr, bus, rear | (values or {}))

  def _user_gas_msg(self, gas):
    values = {"GAS_POSITION": gas}
    return self.packer.make_can_msg_safety("CAR_OVERALL_SIGNALS2", 0, values)

  def _user_brake_msg(self, brake):
    values = {"PEDAL_BRAKE_PRESSED": brake}
    return self.packer.make_can_msg_safety("BRAKE2", 0, values)

  def _speed_msg(self, speed):
    return self.packer.make_can_msg_safety("WHEEL_SPEEDS", 0, wheel_speeds(self.packer, speed))

  def _pcm_status_msg(self, enable):
    values = {"AP_ENABLE_COMMAND": enable, "AP_CANCEL_COMMAND": not enable}
    return self.packer.make_can_msg_safety("STEER_AND_AP_STALK", 0, values)

  def test_main_cancel_button(self):
    self.safety.set_controls_allowed(True)
    self._rx(self.packer.make_can_msg_safety("STEER_AND_AP_STALK", 0, {"AP_CANCEL_COMMAND": 1}))
    self.assertFalse(self.safety.get_controls_allowed())

  def test_only_a_cancel_goes_to_the_camera(self):
    # and no other button with it (bytes 5 and 6), engaged or not
    cancel = bytes(self.packer.make_can_msg("STEER_AND_AP_STALK", 2, {"STEERING_ANGLE": 30, "AP_CANCEL_COMMAND": 1})[1])
    for allowed in (True, False):
      self.safety.set_controls_allowed(allowed)
      for byte, only in ((5, 0x40), (6, 0)):
        for value in range(256):
          msg = common.make_msg(2, 0xA1, 8, dat=cancel[:byte] + bytes([value]) + cancel[byte + 1:])
          self.assertEqual(value == only, self._tx(msg), f"{byte=} {value=:#x}")

  def test_config_per_flag(self):
    # RX checks: 7 shared, + 2 of the MK3's own and 3 of the MK4's. TX: 4 lateral msgs, + with LONG_CONTROL longitudinal,
    # and on the MK4 the ACC cluster and the set-speed click
    long, mk4 = GwmSafetyFlags.LONG_CONTROL, GwmSafetyFlags.MK4
    for param, rx_len, tx_len in ((0, 9, 4), (long, 9, 5), (mk4, 10, 4), (long | mk4, 10, 7)):
      self.safety.set_safety_hooks(CarParams.SafetyModel.gwm, param)
      cfg = self.safety.safety_a.setup.current_safety_config
      self.assertEqual((rx_len, tx_len), (cfg.rx_checks_len, cfg.tx_msgs_len), f"{param=}")
      if not param & long:
        self.safety.set_controls_allowed(True)
        # each at its real length, so only the TX list can reject it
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

  def test_openpilot_engages_only_with_the_panda(self):
    # random stalk, brake and cancel frames into both
    engaged = 0
    for seed in range(40):
      rng = random.Random(seed)
      self._reset_safety_hooks()
      CI = CarInterface(CarInterface.get_params(CAR.GWM_HAVAL_H6, gen_empty_fingerprint(), [], False, False, False))
      stalk, brake = {}, 0
      for step in range(300):
        if rng.random() < 0.15:
          stalk = rng.choice(({}, {}, {"AP_ENABLE_COMMAND": 1}, {"AP_ENABLE_COMMAND": 1}, {"AP_CANCEL_COMMAND": 1}))
        if rng.random() < 0.05:
          brake ^= 1
        frames = [self.packer.make_can_msg(name, 0, values) for name, values in (("BRAKE2", {"PEDAL_BRAKE_PRESSED": brake}), ("STEER_AND_AP_STALK", stalk))]
        for addr, dat, bus in frames:
          self._rx(libsafety_py.make_CANPacket(addr, bus, bytes(dat)))
        ret = CI.update([(step * 10_000_000, frames)])
        engaged += ret.cruiseState.enabled
        if ret.cruiseState.enabled:
          self.assertTrue(self.safety.get_controls_allowed(), f"{seed=} {step=}")
    self.assertGreater(engaged, 0)

  def test_brake_ends_everything(self):
    # steering and ACC, on the pressed frame, until a new pull with the brake up: neither the lever still held nor the release brings them back
    for param in (GwmSafetyFlags.LONG_CONTROL, 0):
      self.safety.set_safety_hooks(CarParams.SafetyModel.gwm, param)
      on = [True, param != 0, param != 0]
      for brake, enable, expected in ((0, 1, on), (1, 1, [False] * 3), (1, 1, [False] * 3), (0, 1, [False] * 3), (0, 0, [False] * 3), (0, 1, on)):
        self._rx(self._user_brake_msg(brake))
        for _ in range(2):
          self._rx(self.packer.make_can_msg_safety("STEER_AND_AP_STALK", 0, {"AP_ENABLE_COMMAND": enable}))
        sent = [self._tx(m) for m in (self._torque_cmd_msg(1), self._send_gas_msg(100), self._send_brake_msg(10))]
        self.assertEqual(expected, sent, f"{param=} {brake=} {enable=}")

  def test_brake_disarms_stock_cruise(self):
    # MK3: a stalk frame seen with the brake pressed drops the ACC main latch, so releasing the brake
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
    self.safety.set_controls_allowed(True)
    for request in range(32):
      for gas in (self.MIN_GAS, 0, 1, 100, self.MAX_GAS):
        for brake in (-1, 0, 1, self.MAX_BRAKE, self.MAX_BRAKE + 1):
          allowed = 0 <= brake <= self.MAX_BRAKE and (gas == 0 or request == REQ_GAS) and (brake == 0 or request in (REQ_BRAKE, REQ_HOLD))
          msg = self.packer.make_can_msg_safety("ACC_CMD", 0, acc_cmd_values(gas, brake, request))
          self.assertEqual(allowed, self._tx(msg), f"{request=} {gas=} {brake=}")

  def test_no_request_while_longitudinal_is_not_allowed(self):
    check_requests(self, self._user_gas_msg, acc_cmd_values, "STANDSTILL_1")

  def test_rx_hook(self):
    # speed
    self.assertTrue(self._rx(self._speed_msg(0)))
    # invalidate checksum
    msg = self._speed_msg(0)
    msg[0].data[0] = 0xFF
    self.assertFalse(self._rx(msg))
    # the block of the rear wheels stops counting, its checksum still right
    for _ in range(common.MAX_WRONG_COUNTERS):
      self.assertTrue(self._rx(self._speed_msg(0)))
    self.safety.set_controls_allowed(True)
    values = wheel_speeds(self.packer, 0)
    for i in range(12):
      valid = i < common.MAX_WRONG_COUNTERS
      self.assertEqual(valid, self._rx(self.packer.make_can_msg_safety("WHEEL_SPEEDS", 0, values)), i)
      self.assertEqual(valid, self.safety.get_controls_allowed(), i)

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

    # brake (0x120 block A checksum)
    self.assertTrue(self._rx(self._user_brake_msg(0)))
    msg = self._user_brake_msg(0)
    msg[0].data[0] ^= 0xFF
    self.assertFalse(self._rx(msg))


class TestGwmOpCruiseSafety(common.SafetyTestBase):
  """MK4 owns its own cruise loop (pcmCruise=False): the panda arms controls on the DOWN detent of the
  stalk (msg 0xC7 GEAR_STALK, position 0x5A exactly), not the FURTHER_DOWN-only msg 161 bit47 that
  the MK3 path uses. Cancel (msg 161), any stalk UP and the brake disarm. Uses the MK4 DBC + flag."""

  TX_MSGS = None  # rx-only arm test; excludes this class from the cross-mode TX scan in common.py
  DBC = "gwm_haval_h6_mk4_generated"
  SAFETY_MODEL = CarParams.SafetyModel.gwm
  SAFETY_PARAM = GwmSafetyFlags.LONG_CONTROL | GwmSafetyFlags.MK4

  def setUp(self):
    super().setUp()
    self._rx(self._gear_stalk_msg(False))

  def test_a_lever_held_from_the_start_does_not_engage(self):
    for held in (STALK_DETENT, STALK_GENTLE):
      self.safety.set_safety_hooks(CarParams.SafetyModel.gwm, self.SAFETY_PARAM | GwmSafetyFlags.FLEX_ENGAGE)
      for position in (held, held, STALK_REST):
        self._rx(self.packer.make_can_msg_safety("GEAR_STALK", 0, {"GEAR_STALK_POSITION": position}))
        self.assertFalse(self.safety.get_controls_allowed())
    self._rx(self._gear_stalk_msg(False))
    self._rx(self._gear_stalk_msg(True))
    self.assertTrue(self.safety.get_controls_allowed())

  def _gear_stalk_msg(self, detent):
    return self.packer.make_can_msg_safety("GEAR_STALK", 0, {"GEAR_STALK_POSITION": STALK_DETENT if detent else STALK_REST})

  def _stalk_msg(self, enable=0, cancel=0):
    values = {"AP_ENABLE_COMMAND": enable, "AP_CANCEL_COMMAND": cancel}
    return self.packer.make_can_msg_safety("STEER_AND_AP_STALK", 0, values)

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
    # a byte with the DOWN and FURTHER bits but not their complements (0x5B, 0x7A, ...) is no detent
    for position in range(256):
      self._reset_safety_hooks()
      self._rx(self._gear_stalk_msg(False))
      self._rx(self.packer.make_can_msg_safety("GEAR_STALK", 0, {"GEAR_STALK_POSITION": position}))
      self.assertEqual(position == STALK_DETENT, self.safety.get_controls_allowed(), f"{position=:#x}")

  def test_further_down_161_does_not_engage(self):
    # msg 161 bit47 (FURTHER_DOWN / AP_ENABLE) arms the MK3 only
    self.assertFalse(self.safety.get_controls_allowed())
    self._rx(self._stalk_msg(enable=1))
    self.assertFalse(self.safety.get_controls_allowed())

  def test_cancel_disengages(self):
    self._rx(self._gear_stalk_msg(True))
    self.assertTrue(self.safety.get_controls_allowed())
    self._rx(self._stalk_msg(cancel=1))
    self.assertFalse(self.safety.get_controls_allowed())

  def _brake(self, pressed):
    self._rx(self.packer.make_can_msg_safety("BRAKE2", 0, {"PEDAL_BRAKE_PRESSED": int(pressed)}))

  def test_brake_disengages(self):
    # moving or not, on the first pressed frame, and the release alone brings nothing back
    for speed in (0., 30.):
      with self.subTest(speed=speed):
        self._rx(self.packer.make_can_msg_safety("WHEEL_SPEEDS", 0, wheel_speeds(self.packer, speed)))
        self._rx(self._gear_stalk_msg(False))
        self._rx(self._gear_stalk_msg(True))
        self.assertTrue(self.safety.get_controls_allowed())
        for pressed in (True, True, False):
          self._brake(pressed)
          self.assertFalse(self.safety.get_controls_allowed())

  def test_either_brake_message_is_the_brake(self):
    # 0x120 has no counter on the MK4: frozen at released, 0xB5 still ends controls; and the other way around
    for brakes in (MK4_BRAKES, MK4_BRAKES[::-1]):
      with self.subTest(first=brakes[0]):
        self._reset_safety_hooks()
        self._rx(self._gear_stalk_msg(False))
        self._rx(self._gear_stalk_msg(True))
        self.assertTrue(self.safety.get_controls_allowed())
        for pressed, (name, sig), brake in ((1, brakes[0], True), (0, brakes[1], True), (0, brakes[0], False)):
          self._rx(self.packer.make_can_msg_safety(name, 0, {sig: pressed}))
          self.assertFalse(self.safety.get_controls_allowed())
          self.assertEqual(brake, self.safety.safety_a.state.brake_pressed)
          self._rx(self._gear_stalk_msg(False))
          self._rx(self._gear_stalk_msg(True))
          self.assertEqual(not brake, self.safety.get_controls_allowed())

  def test_no_engage_with_the_brake_down(self):
    self._brake(True)
    self._rx(self._gear_stalk_msg(True))
    self.assertFalse(self.safety.get_controls_allowed())
    self._brake(False)
    self._rx(self._gear_stalk_msg(True))  # held past the release: no new detent
    self.assertFalse(self.safety.get_controls_allowed())
    self._rx(self._gear_stalk_msg(False))
    self._rx(self._gear_stalk_msg(True))
    self.assertTrue(self.safety.get_controls_allowed())

  def test_light_up_tap_disarms(self):
    # a light UP sets only GEAR_STALK.STALK_UP (no 0xA1 cancel); openpilot turns off on it, so must the panda
    self._rx(self._gear_stalk_msg(True))
    self.assertTrue(self.safety.get_controls_allowed())
    self._rx(self.packer.make_can_msg_safety("GEAR_STALK", 0, {"GEAR_STALK_POSITION": STALK_UP_GENTLE}))
    self.assertFalse(self.safety.get_controls_allowed())

  def test_up_and_down_together_disarm(self):
    # a frame with both bits set must not arm (cancel wins)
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
    # malfunction). The old acc_main_on latch stayed set, so no later stalk press could ever re-arm; it now arms
    # on each fresh detent edge instead.
    # Seen on the road: openpilot engaged for 1.4 s with controls_allowed=0.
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
  """Default and Flex engage modes (GwmEngageMode): they differ only in how controls start. Default: the detent arms
  steering + ACC. Flex: a gentle DOWN released short of the detent arms steering only, a detent steering + ACC. In both,
  the brake and any UP end everything."""

  TX_MSGS = None  # excluded from the cross-mode TX scan in common.py
  DBC = "gwm_haval_h6_mk4_generated"
  SAFETY_MODEL = CarParams.SafetyModel.gwm
  SAFETY_PARAM = GwmSafetyFlags.LONG_CONTROL | GwmSafetyFlags.MK4

  def _set_mode(self, flex, long=True):
    param = GwmSafetyFlags.MK4 | (GwmSafetyFlags.LONG_CONTROL if long else 0) | (GwmSafetyFlags.FLEX_ENGAGE if flex else 0)
    self.safety.set_safety_hooks(CarParams.SafetyModel.gwm, param)
    self._rx(self._speed(10.))
    self._stalk()

  def _speed(self, speed):
    return self.packer.make_can_msg_safety("WHEEL_SPEEDS", 0, wheel_speeds(self.packer, speed * 3.6))

  def _stalk(self, position=STALK_REST):
    self._rx(self.packer.make_can_msg_safety("GEAR_STALK", 0, {"GEAR_STALK_POSITION": position}))

  def _brake(self, pressed, msg=MK4_BRAKES[0]):
    self._rx(self.packer.make_can_msg_safety(msg[0], 0, {msg[1]: int(pressed)}))

  def _gas(self, pressed):
    self._rx(self.packer.make_can_msg_safety("GAS_PEDAL", 0, {"GAS_PEDAL_USER": 10 * pressed}))

  def _cancel(self):
    self._rx(self.packer.make_can_msg_safety("STEER_AND_AP_STALK", 0, {"AP_CANCEL_COMMAND": 1}))

  def _cruise_buttons(self):
    for enable in (1, 0):
      self._rx(self.packer.make_can_msg_safety("STEER_AND_AP_STALK", 0, {"AP_ENABLE_COMMAND": enable}))
      self._rx(self.packer.make_can_msg_safety("WHEEL_ACC_BUTTONS", 0, {"AP_INCREASE_SPEED_COMMAND": enable, "AP_DECREASE_SPEED_COMMAND": enable}))

  def _camera_acc(self, state, request):
    self._rx(self.packer.make_can_msg_safety("ACC", 2, {"CRUISE_STATE_2": state}))
    self._rx(self.packer.make_can_msg_safety("ACC_CMD", 2, mk4_acc_cmd_values(request=request)))

  def _engagements(self):
    # every way to engage: (Flex mode, the pull, whether it arms ACC too)
    return (False, self._detent_pull, True), (True, self._detent_pull, True), (True, self._gentle_pull, False)

  def _steer(self, enable=0x3F, cfg=0xE5, angle=0.):
    values = {"STEER_REQUEST": angle, "EPS_LKAS_ANGLE_ENABLE": enable, "EPS_LKAS_ANGLE_CFG": cfg}
    return self._tx(self.packer.make_can_msg_safety("STEER_CMD", 0, values))

  def _acc_ok(self):
    sent = [self._tx(self.packer.make_can_msg_safety("ACC_CMD", 0, mk4_acc_cmd_values(**v)))
            for v in ({"gas": 100}, {"brake": 10}, {"brake": 40, "request": REQ_HOLD})]
    sent.append(self._tx(self.packer.make_can_msg_safety("WHEEL_ACC_BUTTONS", 2, {"AP_INCREASE_SPEED_COMMAND": 1})))
    self.assertEqual(1, len(set(sent)), sent)
    return sent[0]

  def _gentle_pull(self):
    self._stalk(STALK_GENTLE)
    self._stalk()

  def _detent_pull(self):
    self._stalk(STALK_GENTLE)
    self._stalk(STALK_DETENT)
    self._stalk(STALK_GENTLE)
    self._stalk()

  def test_flex_is_mk4_only(self):
    self.safety.set_safety_hooks(CarParams.SafetyModel.gwm, GwmSafetyFlags.LONG_CONTROL | GwmSafetyFlags.FLEX_ENGAGE)
    self._gentle_pull()
    self.assertFalse(self.safety.get_controls_allowed())

  def test_brake_ends_everything(self):
    # brake with the steering active: controls_allowed drops on that frame and no steering or ACC request is accepted,
    # at any angle or authority, until a new pull with the brake up
    for speed, msg, long in itertools.product((0., 10.), MK4_BRAKES, (True, False)):
      for flex, pull, acc in self._engagements():
        with self.subTest(speed=speed, msg=msg, long=long, flex=flex, pull=pull.__name__):
          self._set_mode(flex, long)
          self._rx(self._speed(speed))
          pull()
          self.assertTrue(self.safety.get_controls_allowed())
          self.assertTrue(self._steer())
          self.assertEqual(acc and long, self._acc_ok())
          for pressed in (True, True, False):
            self._brake(pressed, msg)
            self.assertFalse(self.safety.get_controls_allowed())
            for cfg in range(256):
              self.assertFalse(self._steer(cfg=cfg))
            for angle in (-10., -0.1, 0.1, 10.):
              self.assertFalse(self._steer(angle=angle))
            self.assertFalse(self._acc_ok())
            self.assertTrue(self._steer(enable=0x1F, cfg=0x81))  # the idle frame still goes to the EPS
          pull()
          self.assertTrue(self.safety.get_controls_allowed())
          self.assertTrue(self._steer())

  def test_nothing_arms_with_the_brake_down(self):
    for speed, msg in itertools.product((0., 10.), MK4_BRAKES):
      for flex, pull, _ in self._engagements():
        with self.subTest(speed=speed, msg=msg, flex=flex, pull=pull.__name__):
          self._set_mode(flex)
          self._rx(self._speed(speed))
          self._brake(True, msg)
          for gesture in (pull, self._cruise_buttons):
            gesture()
            self.assertFalse(self.safety.get_controls_allowed())
          self._brake(False, msg)
          self.assertFalse(self.safety.get_controls_allowed())
          self._stalk()
          self.assertFalse(self.safety.get_controls_allowed())
          pull()
          self.assertTrue(self.safety.get_controls_allowed())

  def test_letting_go_after_the_brake_is_no_new_gesture(self):
    # a gentle pull that met the brake, at its start or on the way, arms nothing when the lever goes back to rest
    for msg, start in itertools.product(MK4_BRAKES, (True, False)):
      with self.subTest(msg=msg, start=start):
        self._set_mode(True)
        self._brake(start, msg)
        self._stalk(STALK_GENTLE)
        self._brake(True, msg)
        self._brake(False, msg)
        self._stalk(STALK_GENTLE)
        self._stalk()
        self.assertFalse(self.safety.get_controls_allowed())
        self._gentle_pull()
        self.assertTrue(self.safety.get_controls_allowed())

  def test_nothing_comes_back_after_the_brake(self):
    # one frame of a light tap ends a stop held by the ACC. Then not the car moving, the gas, the cruise buttons nor the camera's
    # own ACC: only a new pull
    for msg in MK4_BRAKES:
      for flex, pull, _ in self._engagements():
        with self.subTest(msg=msg, flex=flex, pull=pull.__name__):
          self._set_mode(flex)
          pull()
          self._rx(self._speed(0.))
          self.assertTrue(self.safety.get_controls_allowed())
          self._brake(True, msg)
          self._brake(False, msg)
          for speed in (0., 1., 10., 0.):
            self._rx(self._speed(speed))
            for step in (lambda: self._gas(True), lambda: self._gas(False), self._cruise_buttons, self._stalk, lambda: self._camera_acc(3, REQ_GAS)):
              step()
              self.assertFalse(self.safety.get_controls_allowed())
              self.assertFalse(self._steer())
              self.assertFalse(self._acc_ok())
          pull()
          self.assertTrue(self.safety.get_controls_allowed())

  def test_gas_and_a_stop_only_pause_the_acc(self):
    # neither ends controls, so nothing is armed again after them: no gas nor brake with the driver on the gas, and a steering
    # only engage gets no ACC from either
    for flex, pull, acc in self._engagements():
      with self.subTest(flex=flex, pull=pull.__name__):
        self._set_mode(flex)
        pull()
        for speed in (10., 0., 10.):
          self._rx(self._speed(speed))
          for gas in (True, False):
            self._gas(gas)
            self.assertTrue(self.safety.get_controls_allowed())
            requests = [self._tx(self.packer.make_can_msg_safety("ACC_CMD", 0, mk4_acc_cmd_values(**v))) for v in ({"gas": 100}, {"brake": 10})]
            self.assertEqual([acc and not gas] * 2, requests)

  def test_a_brake_message_gone_or_wrong_ends_everything(self):
    # BRAKE2 has neither a CRC nor a counter on the MK4: it times out after 1 s, and GAS_PEDAL, with both, has the brake too
    def run(frames, silent=None, wrong=None):
      for i in range(frames):
        self.now += 10_000
        self.safety.set_timer(self.now)
        for name, bus in (("STEER_AND_AP_STALK", 0), ("WHEEL_SPEEDS", 0), ("RX_STEER_RELATED", 0), ("BRAKE2", 0), ("GEAR_STALK", 0),
                          ("GAS_PEDAL", 0), ("STEER_CMD", 2), ("ACC_CMD", 2), ("ACC", 2), ("LATERAL_STATE", 2)):
          values = {"WHEEL_SPEEDS": wheel_speeds(self.packer, 36.), "GEAR_STALK": {"GEAR_STALK_POSITION": STALK_REST}}.get(name, {})
          msg = self.packer.make_can_msg_safety(name, bus, values | ({"COUNTER": 3} if (name, wrong) == ("GAS_PEDAL", "counter") else {}))
          if (name, wrong) == ("GAS_PEDAL", "crc"):
            msg[0].data[24] ^= 0xFF
          if name != silent:
            self._rx(msg)
        if i % 100 == 99:
          self.safety.safety_tick()
        if not self.safety.get_controls_allowed():
          return i + 1
      return None

    for flex, pull, _ in self._engagements():
      for fault, at_most in (({}, None), ({"silent": "BRAKE2"}, 200), ({"silent": "GAS_PEDAL"}, 200), ({"wrong": "crc"}, 1),
                             ({"wrong": "counter"}, common.MAX_WRONG_COUNTERS + 1)):
        with self.subTest(flex=flex, pull=pull.__name__, fault=fault):
          self.now = 0
          self._set_mode(flex)
          run(1)
          run(20)
          pull()
          self.assertIsNone(run(300))
          ended = run(300, **fault)
          if at_most is None:
            self.assertIsNone(ended)
          else:
            self.assertLessEqual(ended or 1000, at_most)
            self.assertFalse(self._steer())
            self.assertFalse(self._acc_ok())

  def test_the_cameras_acc_neither_arms_nor_ends_controls(self):
    # whatever it does by itself. The driver still ends them at any of its states
    ends = (lambda: self._brake(True), lambda: self._brake(True, MK4_BRAKES[1]), self._cancel, lambda: self._stalk(STALK_UP_GENTLE),
            lambda: self._stalk(STALK_UP_FURTHER))
    for flex, pull, acc in self._engagements():
      for state in range(8):
        with self.subTest(flex=flex, pull=pull.__name__, state=state):
          for end in ends:
            self._set_mode(flex)
            for name, sig in MK4_BRAKES:
              self._rx(self.packer.make_can_msg_safety(name, 0, {sig: 0}))
            self._camera_acc(3, REQ_GAS)
            self.assertFalse(self.safety.get_controls_allowed())
            pull()
            for request in range(32):
              self._camera_acc(state, request)
              self.assertTrue(self.safety.get_controls_allowed())
            self.assertTrue(self._steer())
            self.assertEqual(acc, self._acc_ok())
            end()
            self.assertFalse(self.safety.get_controls_allowed())
            self.assertFalse(self._steer())
            self.assertFalse(self._acc_ok())

  def test_default_gentle_pull_arms_nothing(self):
    self._set_mode(False)
    self._gentle_pull()
    self.assertFalse(self.safety.get_controls_allowed())

  def test_flex_gentle_pull_is_steering_only(self):
    self._set_mode(True)
    self._stalk(STALK_GENTLE)
    self.assertFalse(self.safety.get_controls_allowed())  # arms on the release, not the press
    self._stalk()
    self.assertTrue(self.safety.get_controls_allowed())
    self.assertFalse(self._acc_ok())
    self.assertTrue(self._tx(self.packer.make_can_msg_safety("ACC_CMD", 0, mk4_acc_cmd_values())))  # inactive

  def test_flex_the_last_pull_decides_acc(self):
    self._set_mode(True)
    for _ in range(2):
      self._detent_pull()  # the release passes the gentle DOWN: still a detent pull
      self.assertTrue(self._acc_ok())
      self._gentle_pull()
      self.assertTrue(self.safety.get_controls_allowed())
      self.assertFalse(self._acc_ok())

  def test_flex_gentle_pull_while_stopped_changes_nothing(self):
    # the ACC keeps holding the car, and steering only stays steering only
    for flex, pull, acc in self._engagements()[1:]:
      with self.subTest(pull=pull.__name__):
        self._set_mode(flex)
        pull()
        self._rx(self._speed(0.))
        self._gentle_pull()
        self.assertTrue(self.safety.get_controls_allowed())
        self.assertEqual(acc, self._acc_ok())
        self._rx(self._speed(1.))
        self._gentle_pull()
        self.assertTrue(self.safety.get_controls_allowed())
        self.assertFalse(self._acc_ok())
    self._set_mode(True)
    self._rx(self._speed(0.))
    self._gentle_pull()  # from off, as when moving
    self.assertTrue(self.safety.get_controls_allowed())
    self.assertFalse(self._acc_ok())

  def test_up_and_cancel_end_everything(self):
    for end in (lambda: self._stalk(STALK_UP_GENTLE), lambda: self._stalk(STALK_UP_FURTHER), self._cancel):
      for flex, pull, _ in self._engagements():
        with self.subTest(end=end, flex=flex, pull=pull.__name__):
          self._set_mode(flex)
          pull()
          self.assertTrue(self.safety.get_controls_allowed())
          for step in (end, self._stalk):
            step()
            self.assertFalse(self.safety.get_controls_allowed())
            self.assertFalse(self._steer())
            self.assertFalse(self._acc_ok())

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

  def test_mode_change_resets_flex_state(self):
    self._set_mode(True)
    self._gentle_pull()
    self.assertTrue(self.safety.safety_a.state.gwm_flex_lat_only)
    self._set_mode(False)
    self.assertFalse(self.safety.safety_a.state.gwm_flex_lat_only)


class GestureModel:
  """openpilot's side of the stalk for the differential test: the real CarInterface (carstate's per-step
  gestures, brake and cancel) on the same frames, then once per card step selfdrived's rules on its button
  events and brake (mirrored here: opendbc cannot import openpilot)."""

  def __init__(self, flex):
    CP = CarInterface.get_params(CAR.GWM_HAVAL_H6_MK4, gen_empty_fingerprint(), [], True, False, False)
    CP.safetyConfigs[-1].safetyParam |= int(flex)
    self.CI = CarInterface(CP)
    self.t = 0
    self.frames: list = []
    self.enabled = self.acc = False
    self.end_step()  # the parsers subscribe on their first read

  def frame(self, address, dat):
    self.frames.append((address, bytes(dat), 0))

  def end_step(self):
    self.t += 10_000_000
    CS = self.CI.update([(self.t, self.frames)])
    self.frames = []
    cancel = any(b.type == ButtonType.cancel for b in CS.buttonEvents)  # selfdrived: either edge disengages
    for b in CS.buttonEvents:
      if b.pressed and b.type in (ButtonType.setCruise, ButtonType.lkas):  # lkas: Flex, steering only
        self.enabled, self.acc = True, b.type == ButtonType.setCruise
    if cancel or CS.brakePressed:
      self.enabled = False


class TestGwmMk4AngleSafety(common.AngleSteeringSafetyTest):
  """MK4 (angle control): the panda validates the 14-bit STEER_CMD angle with
  steer_angle_cmd_checks_vm (lateral accel/jerk limits via the vehicle model, Tesla-style)."""

  TX_MSGS = None  # angle-focused test class; excluded from the cross-mode TX scan in common.py

  mk4 = "gwm_haval_h6_mk4_generated"

  STEER_ANGLE_MAX = 360  # deg, matches gwm.h max_angle 3600 (0.1 deg units)
  MAX_ANGLE_STEP = 5  # deg per frame
  DEG_TO_CAN = 10

  # vehicle-model path (like Tesla): no v1 rate lookups, the tests that use them are overridden below

  LATERAL_FREQUENCY = 50  # Hz

  cnt_angle_cmd = 0

  DBC = "gwm_haval_h6_mk4_generated"
  SAFETY_MODEL = CarParams.SafetyModel.gwm
  SAFETY_PARAM = GwmSafetyFlags.LONG_CONTROL | GwmSafetyFlags.MK4

  def setUp(self):
    super().setUp()
    self.VM = VehicleModel(CarInterface.get_non_essential_params(CAR.GWM_HAVAL_H6_MK4))
    # engaged as on the car
    self._rx(self.packer.make_can_msg_safety("GEAR_STALK", 0, {"GEAR_STALK_POSITION": STALK_REST}))
    self._rx(self.packer.make_can_msg_safety("GEAR_STALK", 0, {"GEAR_STALK_POSITION": STALK_DETENT}))

  def _speed_msg(self, speed):
    # wheel speed signal is kph (factor 0.05924739); tests pass m/s
    return self.packer.make_can_msg_safety("WHEEL_SPEEDS", 0, wheel_speeds(self.packer, speed * 3.6))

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
    # lateral accel and jerk are tested below. At parking speeds they allow more than these: 360 deg, and 5 deg per frame
    self.safety.set_controls_allowed(True)
    self._reset_speed_measurement(0)
    for sign in (-1, 1):
      for last, angle, ok in ((0, 5, True), (0, 5.1, False), (300, 305, True), (300, 305.1, False), (300, 295, True), (300, 294.9, False),
                              (358, 360, True), (358, 360.1, False)):
        self._reset_angle_measurement(0)
        self.safety.set_desired_angle_last(sign * last * self.DEG_TO_CAN)
        self.assertEqual(ok, self._tx(self._angle_cmd_msg(sign * angle, True)), f"{sign=} {last=} {angle=}")
        # a blocked step starts over from the measured wheel, so sending it again gets nowhere
        self.assertEqual(round(sign * angle * self.DEG_TO_CAN) if ok else 0, self.safety.safety_a.state.desired_angle_last)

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
        max_delta = min(self.MAX_ANGLE_STEP, round_angle_mk4(get_max_angle_delta_vm(speed, self.VM, SafetyAngleParams), -2)) * sign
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

  def test_steering_starts_over_from_the_wheel_after_an_override(self):
    # openpilot goes idle while the driver steers: only at the wheel's angle, and the first command after it starts there too
    self._reset_speed_measurement(10.)
    self._reset_angle_measurement(0)
    self.assertTrue(self._tx(self._angle_cmd_msg(0, True)))
    for wheel in (30., -30.):
      self._reset_angle_measurement(wheel)
      self.assertTrue(self.safety.get_controls_allowed())
      self.assertFalse(self._tx(self._angle_cmd_msg(0, False)))
      for command, ok in ((0, False), (wheel, True)):
        self.assertTrue(self._tx(self._angle_cmd_msg(wheel, False)))
        self.assertEqual(ok, self._tx(self._angle_cmd_msg(command, True)))

  def _driver_torque(self, *torques):
    for torque in torques:
      self._rx(self.packer.make_can_msg_safety("RX_STEER_RELATED", 0, {"B_RX_DRIVER_TORQUE": torque}))

  def test_a_driver_who_keeps_turning_gets_the_wheel(self):
    # over 2.2 Nm to one side in all of the last 6 samples, 0.12 s. Only the steering: idle frames and the ACC go on
    self._reset_speed_measurement(10.)
    self._reset_angle_measurement(3)
    for sign in (-1, 1):
      for torques, ok in (([221] * 6, False), ([1000] * 6, False), ([220] + [221] * 5, True), ([221] * 5 + [220], True), ([1000] * 5 + [-1000], True)):
        with self.subTest(sign=sign, torques=torques):
          self.assertTrue(self._tx(self._angle_cmd_msg(3, False)))
          self._driver_torque(*(sign * t for t in torques))
          self.assertEqual(ok, self._tx(self._angle_cmd_msg(3.2, True)))
          # as after any blocked command, steering starts over from the wheel
          self.assertEqual(32 if ok else 30, self.safety.safety_a.state.desired_angle_last)
          self.assertTrue(self._tx(self._angle_cmd_msg(3, False)))
          self.assertTrue(self._tx(self._acc_cmd_msg(100, 0)))

  def test_openpilot_lets_go_of_the_wheel_before_the_panda_takes_it(self):
    # random hands on the wheel into both, lane changes too: the panda never blocks what the latch still steers
    steered = blocked = 0
    for seed in range(20):
      rng, latch = random.Random(seed), Mk4LatLatch()
      for _ in range(60):
        torque, lane_change = rng.choice((0, 90, 135, 175, 219, 220, 221, 300, 1000)) * rng.choice((-1, 1)), rng.choice((-1, 0, 1))
        for _ in range(rng.randrange(1, 40)):
          self._driver_torque(torque)
          steer = [latch.update(True, torque, 0., 0., 72., lane_change) for _ in range(2)][-1]  # 100 Hz
          ok = self._tx(self._angle_cmd_msg(0, True))
          self.assertTrue(ok or not steer, f"{seed=} {torque=} {lane_change=}")
          steered += steer
          blocked += not ok
    self.assertGreater(min(steered, blocked), 500)

  def _acc_cmd_msg(self, gas=0, brake=0, request=None, state=STATE_REGEN):
    return self.packer.make_can_msg_safety("ACC_CMD", 0, mk4_acc_cmd_values(gas, brake, request, state))

  def test_drive_and_regeneration_only_as_the_camera_sends_them(self):
    # a gas or brake request takes the two pairs of the camera and nothing else. Without one the camera's own fields pass
    self._detent()
    for state in itertools.product((0, 1, 0x7FFFF, 0x80000, 0x80001, 0xFFFFF), (0, 0x1FFFC, 0x1FFFD, 0x1FFFE, 0x1FFFF, 0x20000, 0x3FFFF)):
      for gas, brake, request in ((100, 0, REQ_GAS), (0, 10, REQ_BRAKE), (0, 40, REQ_HOLD)):
        self.assertEqual(state in (STATE_DRIVE, STATE_REGEN), self._tx(self._acc_cmd_msg(gas, brake, request, state)), f"{state=} {request=}")
      self.assertTrue(self._tx(self._acc_cmd_msg(state=state)))

  def test_every_gas_and_brake_of_openpilot_passes(self):
    # from the hardest brake to full gas: no driving personality or planner can ask for more
    self._detent()
    CAN = CanBus(CarInterface.get_non_essential_params(CAR.GWM_HAVAL_H6_MK4))
    camera = bytes(self.packer.make_can_msg("ACC_CMD", 2, mk4_acc_cmd_values())[1])
    for accel in np.linspace(-1, 1, 401).tolist():
      for regen, standstill, hold in itertools.product((False, True), repeat=3):
        addr, dat, bus = create_longitudinal_command_mk4(CAN, camera, accel, True, standstill, regen, accel < 0, hold=hold)
        self.assertTrue(self._tx(libsafety_py.make_CANPacket(addr, bus, dat)), f"{accel=} {regen=} {standstill=} {hold=}")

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

  def test_mk4_gas_and_brake_limits(self):
    # counted from the released brake: BRAKE_CMD -41, or -107 at the most
    for allowed in (True, False):
      self.safety.set_controls_allowed(allowed)
      for request in range(32):
        for gas in (0, 1, 3192, 3193):
          for brake in (-41, -1, 0, 1, 66, 67):
            ok = (allowed or request not in (REQ_GAS, REQ_BRAKE, REQ_HOLD)) and (gas == 0 or (request == REQ_GAS and gas in (1, 3192))) and \
                 (brake == 0 or (request in (REQ_BRAKE, REQ_HOLD) and brake in (1, 66)))
            self.assertEqual(ok, self._tx(self.packer.make_can_msg_safety("ACC_CMD", 0, mk4_acc_cmd_values(gas, brake, request))),
                             f"{allowed=} {request=} {gas=} {brake=}")

  def test_no_request_while_longitudinal_is_not_allowed(self):
    check_requests(self, lambda gas: self.packer.make_can_msg_safety("GAS_PEDAL", 0, {"GAS_PEDAL_USER": gas}), mk4_acc_cmd_values, "STANDSTILL")

  def test_standstill_hold_ends_with_the_driver(self):
    hold = self._acc_cmd_msg(brake=40, request=REQ_HOLD)
    released = self._acc_cmd_msg()

    def gas(pressed):
      for _ in range(2):
        self._rx(self.packer.make_can_msg_safety("GAS_PEDAL", 0, {"GAS_PEDAL_USER": 10 * pressed}))
    self._detent()
    self._rx(self._speed_msg(0.))
    self.assertTrue(self._tx(hold))
    gas(True)
    self.assertFalse(self._tx(hold))
    self.assertTrue(self._tx(released))
    gas(False)
    self.assertTrue(self._tx(hold))
    for end in (lambda: self._brake(True), lambda: self._stalk(STALK_UP_GENTLE)):
      self._brake(False)
      self._detent()
      self.assertTrue(self._tx(hold))
      end()
      self.assertFalse(self._tx(hold))
      self.assertTrue(self._tx(released))

  def test_a_byte_the_lever_never_sends_is_no_release(self):
    # a detent with the brake down, held past its release, then a corrupt byte: the next detent frame is no fresh edge.
    # Any of the lever's own codes but the detent is a release (5A 4B 5A: two detents)
    codes = (STALK_REST, STALK_GENTLE, STALK_DETENT, STALK_UP_GENTLE, STALK_UP_FURTHER)
    for position in range(256):
      with self.subTest(position=hex(position)):
        self.setUp()
        self._brake(True)
        self._detent()
        self._brake(False)
        self._stalk(position)
        self._stalk(STALK_DETENT)
        self.assertEqual(position in codes and position != STALK_DETENT, self.safety.get_controls_allowed())

  def test_further_up_cancel_and_a_gentle_down_engage_nothing(self):
    # FURTHER_UP sets STALK_FURTHER too, but it is no detent; after it, a gentle DOWN engages nothing either
    self._stalk(STALK_UP_FURTHER)
    self.assertFalse(self.safety.get_controls_allowed())
    self._stalk()
    self._stalk(STALK_GENTLE)
    self.assertFalse(self.safety.get_controls_allowed())
    self.assertFalse(self._tx(self._acc_cmd_msg(100, 0)))

  def test_speed_is_a_carstate_rule_and_a_gentle_down_is_nothing(self):
    # the panda keeps the coarse rules and carstate's are narrower (mk4_stalk). A detent at a stop:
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
    # a gentle DOWN held through a controls drop (heartbeat, cancel), then pulled on to the detent, is a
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
    # a re-press while controls are still allowed (openpilot refused the first pull) is still an engagement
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

  def _gesture_campaign(self, flex, seeds=40, steps=250):
    # random stalk / brake / cancel / speed / gear sequences (any order, any stalk byte),
    # split into random card steps, into the panda and into openpilot (real CarInterface): openpilot's rules are
    # narrower, so it is never engaged with the panda's controls off or with ACC the panda blocks
    for seed in range(seeds):
      rng = random.Random(seed)
      hb_phase = rng.randrange(100)
      self.safety.set_safety_hooks(CarParams.SafetyModel.gwm, self.SAFETY_PARAM | flex)
      model = GestureModel(flex)
      for _ in range(3):
        self._send(model, "DRIVE_GEAR", {"DRIVE_MODE_GEAR_REAL": 1})
        self._send(model, "WHEEL_SPEEDS", wheel_speeds(self.packer, 36.))
        self._send(model, "GEAR_STALK", {})
        model.end_step()
      for step in range(steps):
        # a card step drains 0-5 frames (a stalled card more), in bus order
        for _ in range(rng.choice((0, 1, 1, 1, 2, 3, 5))):
          kind = rng.choice(("stalk", "stalk", "stalk", "brake", "speed", "cancel", "gear"))
          if kind == "stalk":
            # the lever's codes, and now and then any byte
            position = rng.choice((STALK_REST, STALK_GENTLE, STALK_DETENT, STALK_DETENT, STALK_UP_GENTLE, STALK_UP_FURTHER))
            self._send(model, "GEAR_STALK", {"GEAR_STALK_POSITION": position if rng.random() < 0.9 else rng.randrange(256)})
          elif kind == "brake":
            name, sig = rng.choice((("BRAKE2", "PEDAL_BRAKE_PRESSED"), ("GAS_PEDAL", "BRAKE_PRESSED")))
            self._send(model, name, {sig: int(rng.random() < 0.3)})
          elif kind == "cancel":
            self._send(model, "STEER_AND_AP_STALK", {"AP_CANCEL_COMMAND": int(rng.random() < 0.2)})
          elif kind == "gear":
            self._send(model, "DRIVE_GEAR", {"DRIVE_MODE_GEAR_REAL": rng.choice((1, 1, 2))})
          else:
            self._send(model, "WHEEL_SPEEDS", wheel_speeds(self.packer, rng.choice((0., 1.4, 1.8, 1.9, 3.6, 36.))))
        model.end_step()
        # openpilot's heartbeat at pandad's 10 Hz, checked at the panda's 1 Hz tick (3 misses: 2-3 s). Not here, by design
        # (the mk4_stalk residue): a bad-CRC frame, or a pull held over that, drops the panda's controls but not openpilot's
        if (step + hb_phase) % 10 == 0:
          self.safety.safety_heartbeat(model.enabled)
        if (step + hb_phase) % 100 == 0:
          self.safety.safety_heartbeat_check()
        self.assertFalse(self.safety.get_controls_allowed() and self.safety.safety_a.state.brake_pressed, f"{seed=} {step=}")
        # the panda may be the more permissive one (a detent at a stop or out of D), never the reverse
        if model.enabled:
          self.assertTrue(self.safety.get_controls_allowed(), f"engaged, panda off: {seed=} {step=}")
          self.assertTrue(self._tx(self._acc_cmd_msg(100, 0)) or not model.acc, f"openpilot ACC on, panda blocking: {seed=} {step=}")

  def test_gestures_agree_with_carstate(self):
    # the panda's ACC authorization and openpilot's gestures, frame by frame
    for flex in (0, GwmSafetyFlags.FLEX_ENGAGE):
      self._gesture_campaign(flex)

  def test_the_torque_request_of_the_mk3_is_blocked(self):
    self._detent()
    self._reset_angle_measurement(0)
    self._set_prev_desired_angle(0)
    for enabled in (True, False):
      msg = self._angle_cmd_msg(0, enabled)
      self.assertTrue(self._tx(msg))
      msg[0].data[15] |= 0x20
      self.assertFalse(self._tx(msg))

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
  (LONG_CONTROL | MK4). The whitelist and fwd config are flag-independent
  in gwm_init, but only this class proves the flags don't widen them; the cruise/steering
  semantics that DO change per flag are covered by the focused classes above."""

  # steer, long, wheel touch, cancel, HUD, ACC cluster, set-speed click
  TX_MSGS = [[0x12B, 0], [0x143, 0], [0x147, 2], [0xA1, 2], [0x23D, 0], [0x2AB, 0], [0x254, 2]]
  RELAY_MALFUNCTION_ADDRS = {0: (0x12B, 0x143, 0x23D, 0x2AB), 2: (0x147,)}
  FWD_BLACKLISTED_ADDRS = {0: [0x147], 2: [0x12B, 0x143, 0x23D, 0x2AB]}

  SAFETY_MODEL = CarParams.SafetyModel.gwm
  SAFETY_PARAM = GwmSafetyFlags.LONG_CONTROL | GwmSafetyFlags.MK4

  # attr-only tests from CarSafetyTest (this class skips the rest of that suite, which needs
  # the per-platform message builders and flag-dependent cruise semantics); the RX ones run on the MK4's table
  DBC = "gwm_haval_h6_mk4_generated"
  RX_QUALITY_FLAGS = common.CarSafetyTest.RX_QUALITY_FLAGS
  test_relay_malfunction = common.CarSafetyTest.test_relay_malfunction
  _rx_check_msg = TestGwmSafety._rx_check_msg
  _rx_check_builders = common.CarSafetyTest._rx_check_builders
  _rx_invalid = common.CarSafetyTest._rx_invalid
  _raw_msg = common.CarSafetyTest._raw_msg
  test_rx_checksum = common.CarSafetyTest.test_rx_checksum
  test_rx_reads_only_signal_bits = common.CarSafetyTest.test_rx_reads_only_signal_bits
  test_rx_counter = common.CarSafetyTest.test_rx_counter
  test_rx_quality_flag = common.CarSafetyTest.test_rx_quality_flag
  test_rx_lagging = common.CarSafetyTest.test_rx_lagging

  def test_carstate_watches_the_same_counters(self):
    # openpilot takes no pull while one of them is unsettled, as the panda may have dropped the frame
    cfg = self.safety.safety_a.setup.current_safety_config
    checks = [cfg.rx_checks[i].msg[0] for i in range(cfg.rx_checks_len)]
    self.assertEqual(GWM_MK4_RX_COUNTER, {m.addr for m in checks if not m.ignore_counter})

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
