"""MK4 end to end: the real CarInterface.update / apply with capnp structs and packed CAN frames, the path card.py takes"""
import random
import unittest

from collections import Counter
from typing import cast

from opendbc.can.dbc import SignalType
from opendbc.can.packer import CANPacker
from opendbc.car import gen_empty_fingerprint, structs
from opendbc.car.gwm.carcontroller import MK4_STOCK_ACC_FRAMES, CarController
from opendbc.car.gwm.carstate import MK4_CRUISE_LONG_PRESS
from opendbc.car.gwm.interface import CarInterface, MK4_EPS_FAULT_FRAMES
from opendbc.car.gwm.mk4_stalk import MK4_STALK_CODES, MK4_STALK_HOLD_FRAMES
from opendbc.car.gwm.values import CAR, GwmSafetyFlags
from opendbc.safety.tests.libsafety import libsafety_py

BT = structs.CarState.ButtonEvent.Type
# GEAR_STALK_POSITION as the lever sends it (each bit with its complement): the detent is exactly 0x5A
DETENT, GENTLE, REST, UP = ({"GEAR_STALK_POSITION": p} for p in (0x5A, 0x4B, 0x0F, 0x2D))
DBC = 'gwm_haval_h6_mk4_generated'


class TestMk4EndToEnd(unittest.TestCase):
  def _ci(self, alpha_long=True, flex=False):
    CP = CarInterface.get_params(CAR.GWM_HAVAL_H6_MK4, gen_empty_fingerprint(), [], alpha_long, False, False)
    if flex:
      CP.safetyConfigs[-1].safetyParam |= GwmSafetyFlags.FLEX_ENGAGE.value
    self.CI = CarInterface(CP)
    self.packer = CANPacker(DBC)
    self.t = 0
    self.camera = True
    self.counters: Counter = Counter()
    self._update()  # carstate's first read subscribes the parsers to each message; frames before that are dropped
    return self.CI

  def setUp(self):
    self._ci()

  def _update(self, *msgs):
    """One card step: msgs are (name, bus, values) frames, all drained in this step. COUNTER signals count up per
    message, as on the car (the parser drops a frame whose counter does not follow)."""
    self.t += 10_000_000
    frames = []
    for name, bus, values in msgs:
      values = dict(values)
      for sig in self.packer.dbc.name_to_msg[name].sigs.values():
        if sig.type == SignalType.COUNTER:
          values[sig.name] = self.counters[(name, bus)] % (sig.max_counter + 1)
      self.counters[(name, bus)] += 1
      frames.append(self.packer.make_can_msg(name, bus, values))
    if self.camera and self.t % 20_000_000 == 0:  # its 50 Hz
      frames += [self.packer.make_can_msg(name, 2, {}) for name in ("STEER_CMD", "ACC_CMD") if not any(name == m[0] for m in msgs)]
    return self.CI.update([(self.t, frames)])

  def _apply(self, lat_active=False, angle=0.0, enabled=None, left_blinker=False):
    CC = structs.CarControl.new_message()
    CC.enabled = lat_active if enabled is None else enabled
    CC.latActive = lat_active
    CC.leftBlinker = left_blinker  # controlsd: openpilot's lane change state toward the left
    CC.actuators.steeringAngleDeg = angle
    return self.CI.apply(CC.as_reader(), self.t)[1]  # card hands the carcontroller a reader (sm['carControl'])

  @staticmethod
  def _events(ret):
    return [(b.type, b.pressed) for b in ret.buttonEvents]

  def test_blindspots(self):
    # byte 10 of every kind of frame in 12.5 h of logs: a car on the left (0x10), on the right (0x04), and the warnings with the blinker on
    for byte, left, right in ((0x00, False, False), (0x10, True, False), (0x04, False, True), (0x14, True, True),
                              (0x32, True, False), (0x0E, False, True), (0x36, True, True), (0x1E, True, True)):
      with self.subTest(byte=hex(byte)):
        self.t += 10_000_000
        ret = self.CI.update([(self.t, [(0x16F, bytes(10) + bytes([byte]) + bytes(53), 0)])])
        self.assertEqual((ret.leftBlindspot, ret.rightBlindspot), (left, right))

  def test_light_stalk_up_is_a_cancel_next_to_a_distance_pulse(self):
    # the dash (3) differs from openpilot's distance (1), so this same step also appends a button press
    self.CI.distance_bars = 1
    ret = self._update(("GEAR_STALK", 0, UP), ("ACC", 2, {"CAR_DISTANCE_SELECTION": 3}))
    self.assertTrue((BT.cancel, True) in self._events(ret))
    self.assertTrue((BT.gapAdjustCruise, True) in self._events(ret))

  def test_a_gentle_down_is_nothing_and_a_drained_detent_is_not_lost(self):
    # one engage gesture, the detent: a gentle DOWN emits nothing; a detent drained with its release still engages
    wheel_speeds = {f"{s}_WHEEL_SPEED": 50. for s in ("FRONT_LEFT", "FRONT_RIGHT", "REAR_LEFT", "REAR_RIGHT")}
    drive = ("DRIVE_GEAR", 0, {"DRIVE_MODE_GEAR_REAL": 1})
    for _ in range(3):
      self._update(("WHEEL_SPEEDS", 0, wheel_speeds), drive, ("GEAR_STALK", 0, REST))
    ret = self._update(("WHEEL_SPEEDS", 0, wheel_speeds), drive, ("GEAR_STALK", 0, GENTLE), ("GEAR_STALK", 0, REST))
    self.assertEqual([], [e for e in self._events(ret) if e[0] in (BT.setCruise, BT.lkas)])
    ret = self._update(("WHEEL_SPEEDS", 0, wheel_speeds), drive, ("GEAR_STALK", 0, DETENT),
                       ("GEAR_STALK", 0, REST))
    self.assertTrue((BT.setCruise, True) in self._events(ret))

  def _moving_in_d(self):
    wheel_speeds = {f"{s}_WHEEL_SPEED": 50. for s in ("FRONT_LEFT", "FRONT_RIGHT", "REAR_LEFT", "REAR_RIGHT")}
    frames = (("WHEEL_SPEEDS", 0, wheel_speeds), ("DRIVE_GEAR", 0, {"DRIVE_MODE_GEAR_REAL": 1}))
    for _ in range(3):
      self._update(*frames, ("GEAR_STALK", 0, REST))
    return frames

  def test_flex_gestures(self):
    for flex in (False, True):
      with self.subTest(flex=flex):
        self._ci(flex=flex)
        car = self._moving_in_d()
        pulls = [self._update(*car, ("GEAR_STALK", 0, p)) for p in (GENTLE, REST, DETENT)]
        pulls += [self._update(*car) for _ in range(MK4_STALK_HOLD_FRAMES)]
        self.assertEqual([BT.lkas, BT.setCruise, BT.resumeCruise] if flex else [BT.setCruise],
                         [t for ret in pulls for t, pressed in self._events(ret) if pressed])
        self.assertEqual([not flex and i == 2 for i in range(len(pulls))], [ret.buttonEnable for ret in pulls])

  def test_flex_gentle_pull_while_stopped_is_ignored(self):
    # not in the step the car stops: the panda may have taken the release while it still moved
    self._ci(flex=True)
    wheel_speeds, gear = self._moving_in_d()
    stopped = ("WHEEL_SPEEDS", 0, {})
    self._update(wheel_speeds, gear, ("GEAR_STALK", 0, GENTLE))
    self.assertTrue((BT.lkas, True) in self._events(self._update(gear, ("GEAR_STALK", 0, REST), stopped)))
    self._update(gear, stopped, ("GEAR_STALK", 0, GENTLE))
    self.assertFalse(self._events(self._update(gear, stopped, ("GEAR_STALK", 0, REST))))

  def test_flex_never_ahead_of_the_panda(self):
    # what the gestures leave on in openpilot is on in the panda too
    self._ci(flex=True)
    safety = libsafety_py.libsafety
    safety.set_safety_hooks(structs.CarParams.SafetyModel.gwm, self.CI.CP.safetyConfigs[-1].safetyParam)
    safety.init_tests()
    car = self._moving_in_d()
    rng = random.Random(0)
    brake = gentle = detent = 0
    moving, engaged, acc = True, False, False
    for _ in range(5000):
      brake = int(rng.random() < (0.5 if brake else 0.05))
      moving ^= rng.random() < 0.1
      frames = [("WHEEL_SPEEDS", 0, {name: value * moving for name, value in car[0][2].items()}), car[1],
                ("BRAKE2", 0, {"PEDAL_BRAKE_PRESSED": brake}), ("GEAR_STALK", 0, {"GEAR_STALK_POSITION": rng.choice(MK4_STALK_CODES)})]
      rng.shuffle(frames)
      for name, bus, values in frames:
        counters = {"BRAKE2": (), "WHEEL_SPEEDS": ("COUNTER", "REAR_COUNTER")}.get(name, ("COUNTER",))
        addr, dat, _ = self.packer.make_can_msg(name, bus, values | dict.fromkeys(counters, self.counters[(name, bus)] % 15))
        safety.safety_rx_hook(libsafety_py.make_CANPacket(addr, bus, dat))
      ret = self._update(*frames)
      for t, _ in self._events(ret):
        if t in (BT.lkas, BT.setCruise) and (engaged or not ret.standstill):  # selfdrived does not engage while stopped
          engaged, acc = True, t == BT.setCruise
          gentle += not acc
          detent += acc
      if ret.brakePressed or (BT.cancel, True) in self._events(ret):
        engaged = acc = False
      self.assertTrue(safety.get_controls_allowed() or not engaged)
      self.assertFalse(acc and safety.safety_a.state.gwm_flex_lat_only)
    self.assertGreater(min(gentle, detent), 100)

  def test_up_and_down_in_one_frame_is_a_cancel_not_a_gesture(self):
    # a frame with both bits is a cancel in the panda (gwm.h), so carstate must not engage on it
    car = self._moving_in_d()
    events = self._events(self._update(*car, ("GEAR_STALK", 0, {"STALK_DOWN": 1, "STALK_FURTHER": 1, "STALK_UP": 1})))
    self.assertFalse((BT.setCruise, True) in events)
    self.assertTrue((BT.cancel, True) in events)

  def test_a_second_detent_after_a_drained_one_is_another_engage(self):
    # a detent drained with its release, then the next detent: two presses
    car = self._moving_in_d()
    self._update(*car, ("GEAR_STALK", 0, DETENT), ("GEAR_STALK", 0, REST))
    events = self._events(self._update(*car, ("GEAR_STALK", 0, DETENT)))
    self.assertTrue((BT.setCruise, True) in events)

  def test_a_gesture_begun_in_neutral_does_not_engage_after_the_shift_to_d(self):
    # DOWN is also the N->D shift; the gear gate holds in every step of the pull, its start included
    for end in ({}, DETENT):
      with self.subTest(end=end):
        self._ci()
        wheel_speeds = ("WHEEL_SPEEDS", 0, {f"{s}_WHEEL_SPEED": 10. for s in ("FRONT_LEFT", "FRONT_RIGHT", "REAR_LEFT", "REAR_RIGHT")})
        for _ in range(3):
          self._update(wheel_speeds, ("DRIVE_GEAR", 0, {"DRIVE_MODE_GEAR_REAL": 2}), ("GEAR_STALK", 0, REST))
        self._update(wheel_speeds, ("GEAR_STALK", 0, GENTLE))
        events = []
        for _ in range(3):
          events += self._events(self._update(wheel_speeds, ("DRIVE_GEAR", 0, {"DRIVE_MODE_GEAR_REAL": 1}), ("GEAR_STALK", 0, GENTLE)))
        events += self._events(self._update(wheel_speeds, ("GEAR_STALK", 0, end)))
        events += self._events(self._update(wheel_speeds, ("GEAR_STALK", 0, REST)))
        self.assertFalse(any(t in (BT.lkas, BT.setCruise) for t, _ in events), events)

  def test_a_held_ap_cancel_around_a_detent_does_not_engage(self):
    # the panda disarms on every 0xA1 cancel frame; a detent drained with them must not engage openpilot
    car = self._moving_in_d()
    cancel = ("STEER_AND_AP_STALK", 0, {"AP_CANCEL_COMMAND": 1})
    self._update(*car, cancel)
    events = self._events(self._update(*car, cancel, ("GEAR_STALK", 0, DETENT)))
    events += self._events(self._update(*car, cancel))
    self.assertFalse((BT.setCruise, True) in events)

  def test_a_brake_tap_drained_in_one_step_is_a_cancel(self):
    # the panda disengaged on the press frame, so selfdrived must too; the brake itself is the step's last frame, as the panda's
    for name, sig in (("BRAKE2", "PEDAL_BRAKE_PRESSED"), ("GAS_PEDAL", "BRAKE_PRESSED")):
      self._ci()
      car = self._moving_in_d()
      ret = self._update(*car, (name, 0, {sig: 1}), (name, 0, {sig: 0}))
      self.assertFalse(ret.brakePressed)
      self.assertTrue((BT.cancel, True) in self._events(ret))
      ret = self._update(*car, (name, 0, {sig: 1}))
      self.assertTrue(ret.brakePressed)
      self.assertFalse((BT.cancel, True) in self._events(ret))

  def test_hands_off_warning_hidden_only_while_engaged(self):
    warning = bytes(19) + b"\x30" + bytes(44)
    for enabled in (True, False):
      self._raw((0x23D, warning, 2))
      out = [dat for addr, dat, _ in self._apply(enabled=enabled) if addr == 0x23D]
      self.assertEqual([dat[19] for dat in out], [0x00 if enabled else 0x30])

  def test_a_single_packet_is_a_list_of_one(self):
    frame = self.packer.make_can_msg("DRIVE_GEAR", 0, {"DRIVE_MODE_GEAR_REAL": 1})
    self.assertEqual(self.CI.update((self.t + 10_000_000, [frame])).gearShifter, structs.CarState.GearShifter.drive)

  def test_gears(self):
    gear = structs.CarState.GearShifter
    for value, expected in enumerate((gear.park, gear.drive, gear.neutral, gear.reverse)):
      self.assertEqual(self._update(("DRIVE_GEAR", 0, {"DRIVE_MODE_GEAR_REAL": value})).gearShifter, expected)

  def test_doors_and_seatbelt(self):
    self.assertFalse(self._update(("DOOR_DRIVER", 0, {}), ("SEATBELT", 0, {})).doorOpen)
    for door in ("DOOR_DRIVER_OPEN", "DOOR_FRONT_RIGHT_OPEN", "DOOR_REAR_LEFT_OPEN", "DOOR_REAR_RIGHT_OPEN"):
      self.assertTrue(self._update(("DOOR_DRIVER", 0, {door: 1})).doorOpen, door)
    for state in (0, 1):
      self.assertEqual(self._update(("SEATBELT", 0, {"SEAT_BELT_DRIVER_STATE": state})).seatbeltUnlatched, bool(state))

  def test_eps_fault_bit_only_counts_after_1s(self):
    # the bit comes and goes in normal driving
    for held in (1, 100, 101):
      self._update(("RX_STEER_RELATED", 0, {}))
      ret = [self._update(("RX_STEER_RELATED", 0, {"EPS_FAULT_PERMANENT": 1})) for _ in range(held)][-1]
      self.assertEqual(ret.steerFaultTemporary, held > 100)
    self.assertFalse(self._update(("RX_STEER_RELATED", 0, {})).steerFaultTemporary)

  def test_standstill_is_the_wheels_alone(self):
    # the panda's vehicle_moving reads the wheels, not the camera's standstill request
    for kph, camera in ((0., 0), (0., 1), (5., 0), (5., 1)):
      wheel_speeds = {f"{s}_WHEEL_SPEED": kph for s in ("FRONT_LEFT", "FRONT_RIGHT", "REAR_LEFT", "REAR_RIGHT")}
      ret = self._update(("WHEEL_SPEEDS", 0, wheel_speeds), ("ACC_CMD", 2, {"STANDSTILL": camera}))
      self.assertEqual(ret.standstill, kph == 0., (kph, camera))

  def test_a_detent_as_the_brake_comes_up_engages_nothing(self):
    # the brake down at the end of the last step and released in the detent's: the panda saw the detent with the brake down
    car = self._moving_in_d()
    self._update(*car, ("BRAKE2", 0, {"PEDAL_BRAKE_PRESSED": 1}))
    self._no_engage((*car, ("GEAR_STALK", 0, DETENT), ("BRAKE2", 0, {"PEDAL_BRAKE_PRESSED": 0})))

  def _raw(self, *frames):
    """One card step of raw (address, bytes, bus) frames, for ones the packer cannot make (bad CRC)."""
    self.t += 10_000_000
    return self.CI.update([(self.t, list(frames))])

  def _packed(self, name, values):
    return self.packer.make_can_msg(name, 0, values)

  def _stopped_in_d(self):
    stopped = (("WHEEL_SPEEDS", 0, {f"{s}_WHEEL_SPEED": 0. for s in ("FRONT_LEFT", "FRONT_RIGHT", "REAR_LEFT", "REAR_RIGHT")}),
               ("DRIVE_GEAR", 0, {"DRIVE_MODE_GEAR_REAL": 1}))
    for _ in range(3):
      self._update(*stopped, ("GEAR_STALK", 0, REST))
    return stopped

  def test_a_speed_frame_with_a_bad_crc_does_not_make_the_car_move(self):
    # the panda drops it; carstate must not read it as moving
    self._stopped_in_d()
    moving = self._packed("WHEEL_SPEEDS", {f"{s}_WHEEL_SPEED": 36. for s in ("FRONT_LEFT", "FRONT_RIGHT", "REAR_LEFT", "REAR_RIGHT")})
    detent = self._packed("GEAR_STALK", DETENT)
    bad = (moving[0], bytes([moving[1][0] ^ 1]) + moving[1][1:], 0)
    events = []
    for stalk in (detent, self._packed("GEAR_STALK", REST)):
      ret = self._raw(bad, stalk)
      self.assertEqual(0., ret.vEgoRaw)
      events += self._events(ret)
    self.assertFalse(any(t in (BT.setCruise, BT.lkas) for t, _ in events), events)

  @staticmethod
  def _wheels(front, rear=None):
    rear = front if rear is None else rear
    return ("WHEEL_SPEEDS", 0, {"FRONT_LEFT_WHEEL_SPEED": front, "FRONT_RIGHT_WHEEL_SPEED": front,
                                "REAR_LEFT_WHEEL_SPEED": rear, "REAR_RIGHT_WHEEL_SPEED": rear})

  def _no_engage(self, *steps):
    events = []
    for step in steps:
      events += self._events(self._update(*step))
    self.assertFalse(any(t in (BT.setCruise, BT.lkas) for t, _ in events), events)

  def test_a_pull_that_reaches_its_detent_at_a_stop_counts_for_nothing(self):
    # [gentle moving][stop + detent][release] engaged on motion checked only at DOWN
    gear = ("DRIVE_GEAR", 0, {"DRIVE_MODE_GEAR_REAL": 1})
    for _ in range(3):
      self._update(self._wheels(36.), gear, ("GEAR_STALK", 0, REST))
    self._update(self._wheels(36.), gear, ("GEAR_STALK", 0, GENTLE))
    self._no_engage((self._wheels(0.), gear, ("GEAR_STALK", 0, DETENT)), (self._wheels(0.), gear, ("GEAR_STALK", 0, REST)))

  def test_a_malformed_detent_byte_engages_nothing(self):
    # DOWN and FURTHER without their complements is no detent, as in the panda
    car = self._moving_in_d()
    for position in (0x5B, 0x58, 0x7A, 0xDA, 0x5E):
      self._no_engage((*car, ("GEAR_STALK", 0, {"GEAR_STALK_POSITION": position})), (*car, ("GEAR_STALK", 0, REST)))

  def test_a_corrupt_sample_inside_a_held_detent_is_no_release(self):
    # [brake, 5A] [brake up, 5B] [5A] [0F]: the second 5A is still the detent pulled with the brake down
    car = self._moving_in_d()
    brake, no_brake = (("BRAKE2", 0, {"PEDAL_BRAKE_PRESSED": p}) for p in (1, 0))
    self._no_engage((*car, brake, ("GEAR_STALK", 0, DETENT)),
                    (*car, no_brake, ("GEAR_STALK", 0, {"GEAR_STALK_POSITION": 0x5B})),
                    (*car, no_brake, ("GEAR_STALK", 0, DETENT)), (*car, no_brake, ("GEAR_STALK", 0, REST)))

  def test_a_corrupt_first_down_cannot_hide_a_shift_into_d(self):
    # [N, 5B] [D] x4 [D, 5A] [D, 0F] engaged ACC: the shift's first DOWN was a corrupt byte
    for first in (0x5B, 0x1A):
      with self.subTest(first=hex(first)):
        self._ci()
        speed = self._wheels(7.2)
        neutral, drive = ("DRIVE_GEAR", 0, {"DRIVE_MODE_GEAR_REAL": 2}), ("DRIVE_GEAR", 0, {"DRIVE_MODE_GEAR_REAL": 1})
        for _ in range(5):
          self._update(speed, neutral, ("GEAR_STALK", 0, REST))
        steps = [(speed, neutral, ("GEAR_STALK", 0, {"GEAR_STALK_POSITION": first}))] + [(speed, drive)] * 4
        steps += [(speed, drive, ("GEAR_STALK", 0, DETENT))] + [(speed, drive)] * 4 + [(speed, drive, ("GEAR_STALK", 0, REST))]
        self._no_engage(*steps)

  def test_a_speed_frame_with_a_stuck_counter_does_not_make_the_car_move(self):
    # the panda drops 0x13B after 5 counters that do not follow; so does the CANParser
    stopped = self._stopped_in_d()
    counter = (self.counters[("WHEEL_SPEEDS", 0)] - 1) % 15

    def stuck(kph):
      return self.packer.make_can_msg("WHEEL_SPEEDS", 0, {**self._wheels(kph)[2], "COUNTER": counter})
    for _ in range(4):
      self._raw(stuck(0.))
    ret = self._raw(stuck(36.))
    self.assertEqual(0., ret.vEgoRaw)
    self._no_engage((stopped[1], ("GEAR_STALK", 0, DETENT)), (stopped[1], ("GEAR_STALK", 0, REST)))

  def test_no_pull_counts_until_the_counter_history_is_clean(self):
    # card's and the panda's counter histories start apart (pandad sets the safety mode after card
    # starts parsing), so a frame one layer drops the other may use: no pull counts while the parser's is unsettled
    car = self._moving_in_d()
    cancel_clear = ("STEER_AND_AP_STALK", 0, {})
    for _ in range(3):
      self._update(*car, cancel_clear, ("GEAR_STALK", 0, REST))
    jump = self.packer.make_can_msg("STEER_AND_AP_STALK", 0, {"COUNTER": (self.counters[cancel_clear[:2]] + 5) % 15})
    frames = [self.packer.make_can_msg(name, bus, values) for name, bus, values in car]
    detent = ("GEAR_STALK", 0, DETENT)
    events = self._events(self._raw(*frames, jump, self.packer.make_can_msg(*detent)))
    events += self._events(self._update(*car, cancel_clear, ("GEAR_STALK", 0, REST)))
    self.assertFalse(any(t in (BT.setCruise, BT.lkas) for t, _ in events), events)
    for _ in range(5):  # the history settles on frames that follow
      self._update(*car, cancel_clear, ("GEAR_STALK", 0, REST))
    self.assertTrue((BT.setCruise, True) in self._events(self._update(*car, cancel_clear, detent)))

  def test_neutral_in_the_step_before_the_pull_voids_it(self):
    # every gear frame of the last step counts too, not only its last
    car = self._moving_in_d()
    self._update(car[0], ("DRIVE_GEAR", 0, {"DRIVE_MODE_GEAR_REAL": 2}), ("DRIVE_GEAR", 0, {"DRIVE_MODE_GEAR_REAL": 1}),
                 ("GEAR_STALK", 0, REST))
    self._no_engage((*car, ("GEAR_STALK", 0, DETENT)), (*car, ("GEAR_STALK", 0, REST)))

  def test_neutral_drained_between_two_drive_frames_voids_the_pull(self):
    # N and back to D in one step is a shift; the gear gate reads every DRIVE_GEAR frame of the step
    car = self._moving_in_d()

    def gear(g):
      return ("DRIVE_GEAR", 0, {"DRIVE_MODE_GEAR_REAL": g})
    events = self._events(self._update(car[0], gear(1), gear(2), ("GEAR_STALK", 0, DETENT), gear(1)))
    events += self._events(self._update(*car, ("GEAR_STALK", 0, REST)))
    self.assertFalse(any(t in (BT.setCruise, BT.lkas) for t, _ in events), events)

  def test_a_brake_pressed_and_released_with_the_detent_engages_nothing(self):
    # every brake frame of the step counts, not only the last
    car = self._moving_in_d()
    self._no_engage((*car, ("BRAKE2", 0, {"PEDAL_BRAKE_PRESSED": 1}), ("BRAKE2", 0, {"PEDAL_BRAKE_PRESSED": 0}),
                     ("GEAR_STALK", 0, DETENT)))

  def test_the_last_gas_frame_decides(self):
    # as in the panda, which gas does not disengage
    car = self._moving_in_d()
    for first, last in ((20, 0), (0, 20)):
      ret = self._update(*car, ("GAS_PEDAL", 0, {"GAS_PEDAL_USER": first}), ("GAS_PEDAL", 0, {"GAS_PEDAL_USER": last}))
      self.assertEqual(last > 0, ret.gasPressed)

  def test_stalk_up_is_not_lost_when_two_frames_arrive_in_one_step(self):
    ret = self._update(("GEAR_STALK", 0, UP), ("GEAR_STALK", 0, REST))
    self.assertTrue((BT.cancel, True) in self._events(ret))

  def test_no_distance_pulses_without_openpilot_long(self):
    self._ci(alpha_long=False)
    self.CI.distance_bars = 1
    for _ in range(100):
      ret = self._update(("ACC", 2, {"CAR_DISTANCE_SELECTION": 3}))
      self.assertNotIn(BT.gapAdjustCruise, [t for t, _ in self._events(ret)])

  def test_idle_steer_pair_even_when_the_camera_asserts_0x3f(self):
    # the camera's own 0x3f, copied with our angle, was blocked by the panda (~700-1000/drive)
    self._update(("STEER_CMD", 2, {"EPS_LKAS_ANGLE_ENABLE": 0x3F, "EPS_LKAS_ANGLE_CFG": 0xE5}))
    steer = [dat for addr, dat, bus in self._apply(lat_active=False) if addr == 0x12B and bus == 0]
    self.assertEqual(len(steer), 1)
    self.assertEqual((steer[0][21], steer[0][22]), (0x1F, 0x81))

  def _camera_frame(self, addr, k):
    # the camera's counters and its SecOC trailer: a freshness value (+4 per frame) and 6 MAC bytes
    dat = bytearray(64)
    for i in ((15, 23) if addr == 0x12B else (7, 15, 23, 31)):
      dat[i] = k % 15
    dat[56:58] = (4 * k & 0xFFFF).to_bytes(2, "big")
    dat[58:] = bytes((k * 37 + i) & 0xFF for i in range(6))
    return addr, bytes(dat), 2

  def test_each_camera_frame_goes_out_exactly_once(self):
    # a jittery 50 Hz camera drifting against the 100 Hz loop gives 0, 1 or 2 frames per step: on a real drive
    # sending the last one on every second step repeated and skipped counters, and the EPS let go for 10 s
    rng = random.Random(0)
    cam_t, k = 0., 0
    sent: dict[int, list[bytes]] = {0x12B: [], 0x143: []}
    for step in range(1, 2001):
      frames = []
      while cam_t < step * 10.:
        frames += [self._camera_frame(addr, k) for addr in sent]
        cam_t += 20.06 + rng.uniform(-3., 3.)
        k += 1
      self._raw(*frames)
      for addr, dat, bus in self._apply(lat_active=True):
        if bus == 0 and addr in sent:
          sent[addr].append(dat)
    self.assertGreater(k, 900)
    for addr, dats in sent.items():
      self.assertEqual([self._camera_frame(addr, i)[1][56:] for i in range(k)], [d[56:] for d in dats], hex(addr))
    self.assertEqual([(i + 1) % 15 for i in range(k)], [d[15] & 0x0F for d in sent[0x12B]])

  def test_nothing_is_sent_before_or_between_camera_frames(self):
    self.camera = False
    for frames in ([], [self._camera_frame(0x12B, 0), self._camera_frame(0x143, 0)], [], []):
      self._raw(*frames)
      sent = [addr for addr, _, bus in self._apply(lat_active=True) if bus == 0 and addr in (0x12B, 0x143)]
      self.assertEqual([addr for addr, _, _ in frames], sent)

  def test_every_blocked_frame_is_relayed_once(self):
    self.camera = False
    relayed = ((0x147, 0, 2), (0x23D, 2, 0), (0x2AB, 2, 0))
    for n in (0, 1, 2, 0):
      self._raw(*[(addr, bytes([0] * 63 + [k]), src) for addr, src, _ in relayed for k in range(n)])
      sent = self._apply()
      for addr, _, bus in relayed:
        self.assertEqual(list(range(n)), [dat[63] for a, dat, b in sent if (a, b) == (addr, bus)], hex(addr))

  def _drive(self, kph, tq=0., angle=0., n=1):
    """n card steps at kph with driver torque tq; openpilot asks to steer at `angle`. Returns lat_active_out per step."""
    wheel_speeds = {f"{s}_WHEEL_SPEED": kph for s in ("FRONT_LEFT", "FRONT_RIGHT", "REAR_LEFT", "REAR_RIGHT")}
    out = []
    for _ in range(n):
      self._update(("RX_STEER_RELATED", 0, {"A_RX_STEER_REQUESTED": 1, "B_RX_DRIVER_TORQUE": tq}), ("WHEEL_SPEEDS", 0, wheel_speeds))
      self._apply(lat_active=True, angle=angle)
      out.append(cast(CarController, self.CI.CC).lat_active_out)
    return out

  def test_latch_gets_kph_and_the_commanded_angle(self):
    # carcontroller wiring of rule 4: speed in kph (100 kph >= 40) and actuators.steeringAngleDeg as the command
    self._drive(100., n=5)
    self.assertGreater(self.CI.CS.out.vEgoRaw * 3.6, 90.)
    self._drive(100., tq=250.)                                    # grab
    self.assertFalse(any(self._drive(100., tq=70., angle=10., n=300)))  # hand on, openpilot 10 deg away: still the driver's
    self.assertTrue(self._drive(100., tq=70., n=150)[-1])          # openpilot agrees with the wheel: hold runs out

  def test_lane_change_nudge_starts_the_change_and_keeps_openpilot_steering(self):
    wheel_speeds = {f"{s}_WHEEL_SPEED": 80. for s in ("FRONT_LEFT", "FRONT_RIGHT", "REAR_LEFT", "REAR_RIGHT")}

    def step(tq, blink, lc):
      ret = self._update(("RX_STEER_RELATED", 0, {"A_RX_STEER_REQUESTED": 1, "B_RX_DRIVER_TORQUE": tq}), ("WHEEL_SPEEDS", 0, wheel_speeds),
                         ("LIGHTS", 0, {"LEFT_TURN_SIGNAL": int(blink)}))
      self._apply(lat_active=True, left_blinker=lc)
      return ret
    for _ in range(5):
      step(0., True, True)
    # carstate: a 120 nudge toward the left blinker held 0.1 s is steeringPressed (DesireHelper starts the change);
    # a one-frame blip is not, and neither is the same torque against the blinker
    self.assertFalse(step(120., True, True).steeringPressed)
    step(0., True, True)
    self.assertTrue([step(120., True, True).steeringPressed for _ in range(10)][-1])
    for _ in range(3):
      step(0., True, True)
    self.assertFalse(any(step(-120., True, True).steeringPressed for _ in range(12)))
    # carcontroller: a sustained 180 nudge does not hand the wheel to the driver while the lane change is on
    for _ in range(100):
      step(180., True, True)
    self.assertTrue(cast(CarController, self.CI.CC).lat_active_out)
    # below lane change speed the blinker is a turn: 120 is not pressed
    ws_slow = {f"{s}_WHEEL_SPEED": 20. for s in ("FRONT_LEFT", "FRONT_RIGHT", "REAR_LEFT", "REAR_RIGHT")}
    for _ in range(3):
      ret = self._update(("RX_STEER_RELATED", 0, {"A_RX_STEER_REQUESTED": 1, "B_RX_DRIVER_TORQUE": 0.}), ("WHEEL_SPEEDS", 0, ws_slow),
                         ("LIGHTS", 0, {"LEFT_TURN_SIGNAL": 1}))
    for _ in range(3):
      ret = self._update(("RX_STEER_RELATED", 0, {"A_RX_STEER_REQUESTED": 1, "B_RX_DRIVER_TORQUE": 120.}), ("WHEEL_SPEEDS", 0, ws_slow),
                         ("LIGHTS", 0, {"LEFT_TURN_SIGNAL": 1}))
    self.assertFalse(ret.steeringPressed)
    for _ in range(5):
      step(0., True, True)
    # without openpilot's lane change (blinker only, assist not on), the same push is a takeover
    for _ in range(20):
      step(180., True, False)
    self.assertFalse(cast(CarController, self.CI.CC).lat_active_out)

  def test_authority_byte_waits_for_the_eps_before_ramping(self):
    # the OEM camera holds 3F/81 until A_RX = 1 (4 frames)
    cfg = []
    for _ in range(10):
      self._update(("RX_STEER_RELATED", 0, {"A_RX_STEER_REQUESTED": 2}))
      cfg += [dat[22] for addr, dat, bus in self._apply(lat_active=True) if addr == 0x12B and bus == 0]
    self.assertTrue(all(c == 0x81 for c in cfg))
    for _ in range(4):
      self._update(("RX_STEER_RELATED", 0, {"A_RX_STEER_REQUESTED": 1}))
      cfg += [dat[22] for addr, dat, bus in self._apply(lat_active=True) if addr == 0x12B and bus == 0]
    self.assertGreater(cfg[-1], 0x81)

  def test_authority_byte_ramp_does_not_stall_on_an_a_rx_dip(self):
    cfg = []
    for rx in [1] * 6 + [2] * 6 + [1] * 60:
      self._update(("RX_STEER_RELATED", 0, {"A_RX_STEER_REQUESTED": rx}))
      cfg += [dat[22] for addr, dat, bus in self._apply(lat_active=True) if addr == 0x12B and bus == 0]
    self.assertTrue(all(b > a for a, b in zip(cfg[1:], cfg[2:], strict=False) if b < 0xE5))  # strictly rising once started
    self.assertEqual(cfg[-1], 0xE5)

  def test_authority_byte_ramps_like_the_oem_camera(self):
    # 0x3F with 0x81 first, then +4 per 20 ms frame to 0xE5; idle drops straight to 0x81
    cfg = []
    for _ in range(80):
      self._update(("RX_STEER_RELATED", 0, {"A_RX_STEER_REQUESTED": 1}))
      cfg += [(dat[21], dat[22]) for addr, dat, bus in self._apply(lat_active=True) if addr == 0x12B and bus == 0]
    self.assertEqual(cfg[0], (0x3F, 0x81))
    self.assertEqual([c for _, c in cfg[:4]], [0x81, 0x85, 0x89, 0x8D])
    self.assertEqual(cfg[25], (0x3F, 0xE5))
    self.assertTrue(all(c == (0x3F, 0xE5) for c in cfg[25:]))
    self._update(("STEER_CMD", 2, {}))
    idle = [dat for addr, dat, bus in self._apply(lat_active=False) if addr == 0x12B and bus == 0]
    self.assertEqual((idle[0][21], idle[0][22]), (0x1F, 0x81))

  SCROLL = {BT.accelCruise: "AP_INCREASE_SPEED_COMMAND", BT.decelCruise: "AP_DECREASE_SPEED_COMMAND"}

  def _scroll_held(self, button, pattern):
    """Frames the synthetic press is held for a raw wheel pattern: one entry per 10 ms step, an int (one frame) or a
    list (frames drained together). One click holds MK4_SCROLL_HOLD frames (one 5 km/h step); each extra click adds a
    long-press cycle."""
    held, pressed = 0, False
    for raw in pattern + [0] * 200:
      frames = raw if isinstance(raw, list) else [raw]
      ret = self._update(*[("WHEEL_ACC_BUTTONS", 0, {self.SCROLL[button]: r}) for r in frames])
      for b in ret.buttonEvents:
        if b.type == button:
          pressed = b.pressed
      held += pressed
    return held

  def test_scroll_pulses_49_ms_apart_are_one_click(self):
    # the camera stepped once (55->50) for two pulses 49 ms apart, openpilot twice (55->45)
    for button in self.SCROLL:
      one = self._scroll_held(button, [1] * 5)
      self.assertEqual(self._scroll_held(button, [1] * 5 + [0] * 5 + [1] * 5), one, button)

  def test_scroll_pulses_455_ms_apart_are_two_clicks(self):
    for button in self.SCROLL:
      one = self._scroll_held(button, [1] * 5)
      self.assertEqual(self._scroll_held(button, [1] * 5 + [0] * 45 + [1] * 5), one + MK4_CRUISE_LONG_PRESS, button)

  def test_click_drained_with_its_release_in_one_step_counts(self):
    # a click is one 0x254 frame; [1, 0] in one card step read 0 from vl
    for button in self.SCROLL:
      self.assertEqual(self._scroll_held(button, [[1, 0]]), self._scroll_held(button, [1]), button)

  def test_click_on_the_frame_the_hold_runs_out_adds_one_step(self):
    # it reloaded a fresh hold on top of the running press, +4 frames per click until one click made two steps
    for button in self.SCROLL:
      one = self._scroll_held(button, [1])
      self.assertEqual(self._scroll_held(button, [1] + [0] * (one - 1) + [1]), one + MK4_CRUISE_LONG_PRESS, button)

  def _engage(self):
    for _ in range(2):
      self._update(("RX_STEER_RELATED", 0, {"A_RX_STEER_REQUESTED": 1}))
      self._apply(lat_active=True)
    self.assertTrue(cast(CarController, self.CI.CC).lat_active_out)

  def _eps_not_obeying(self, frames, desired, enabled=True):
    """controlsd's loop: latActive drops while carState reports the fault (controlsd.py CC.latActive)."""
    ret = None
    faults = []
    for _ in range(frames):
      ret = self._update(("RX_STEER_RELATED", 0, {"A_RX_STEER_REQUESTED": 2}))
      faults.append(ret.steerFaultTemporary)
      self._apply(lat_active=enabled and not ret.steerFaultTemporary, angle=desired, enabled=enabled)
    return ret, faults

  def test_eps_not_obeying_hands_off_raises_a_fault(self):
    # wheel at 0, plan at 10 deg, EPS refusing, no driver torque: the steering stopped and nothing said so
    self._engage()
    self.assertFalse(self._eps_not_obeying(MK4_EPS_FAULT_FRAMES, 10.0)[0].steerFaultTemporary)
    # held through the 3 s soft disable, though latActive dropped and stopped the counter
    _, faults = self._eps_not_obeying(300, 10.0)
    self.assertTrue(all(faults[5:]))
    # selfdrived disengaged: the fault clears so the next engage starts fresh
    self.assertFalse(any(self._eps_not_obeying(3, 10.0, enabled=False)[1][1:]))

  def test_eps_not_obeying_on_the_plan_is_not_a_fault(self):
    # the re-arm still has attempts left; once it is out of them, test_mk4_rearm.py
    self._engage()
    self.assertFalse(any(self._eps_not_obeying(MK4_EPS_FAULT_FRAMES + 50, 0.5)[1]))

  def test_wheel_left_idle_while_the_driver_turns_is_not_a_fault(self):
    # the driver took a corner (one firm grab) and lets it unwind with light hands at 200 deg: the carcontroller leaves the
    # wheel idle until it is back near center, so the EPS does not obey and the wheel is far off the plan; with
    # CC.latActive still on that read as a fault after ~3 s (the 1.5 s grab hold-off + 1.5 s count).
    self._engage()
    stalk = {"STEERING_ANGLE": 200., "STEERING_DIRECTION": 0}
    self._update(("RX_STEER_RELATED", 0, {"A_RX_STEER_REQUESTED": 1, "B_RX_DRIVER_TORQUE": 250}), ("STEER_AND_AP_STALK", 0, stalk))
    self._apply(lat_active=True)
    for _ in range(MK4_EPS_FAULT_FRAMES * 3):
      ret = self._update(("RX_STEER_RELATED", 0, {"A_RX_STEER_REQUESTED": 2}), ("STEER_AND_AP_STALK", 0, stalk))
      self.assertFalse(ret.steerFaultTemporary)
      self._apply(lat_active=True)
      self.assertFalse(cast(CarController, self.CI.CC).lat_active_out)

  def test_the_cameras_acc_ends_with_openpilot(self):
    # a light stalk UP reaches openpilot only: cancel the camera's ACC too, until it is off
    panda = libsafety_py.libsafety
    for alpha_long in (True, False):
      for on in ((3, 12), (5, 20), (2, 25)):  # CRUISE_STATE_2, BRAKE_OR_GAS_REQ: driving, driver on the gas, holding the car
        off = (2, 8)
        with self.subTest(alpha_long=alpha_long, on=on):
          self._ci(alpha_long)
          panda.set_safety_hooks(structs.CarParams.SafetyModel.gwm, self.CI.CP.safetyConfigs[-1].safetyParam)
          panda.init_tests()

          def cancels(state, enabled, steps=5):
            sent = []
            for _ in range(steps):
              self._update(("ACC", 2, {"CRUISE_STATE_2": state[0]}), ("ACC_CMD", 2, {"BRAKE_OR_GAS_REQ": state[1]}),
                           ("STEER_AND_AP_STALK", 0, {"STEERING_ANGLE": 12.3}))
              for addr, dat, bus in self._apply(enabled=enabled):
                if addr == 0xA1:
                  self.assertTrue(panda.safety_tx_hook(libsafety_py.make_CANPacket(addr, bus, dat)))
                  sent.append((bus, dat[5] >> 6 & 1, dat[7] & 0xF))
            return sent

          self.assertEqual([], cancels(on, False, MK4_STOCK_ACC_FRAMES))
          # still on: a pull that openpilot refused, or the driver's own ACC without openpilot longitudinal
          self.assertEqual(5 if alpha_long else 0, len(cancels(on, False)))
          self.assertEqual([], cancels(off, False))
          self.assertEqual([], cancels(on, True))
          stalk = self.counters[("STEER_AND_AP_STALK", 0)]
          self.assertEqual([(2, 1, (stalk + i + 1) % 15) for i in range(5)], cancels(on, False))
          self.assertEqual([], cancels(off, False))
          self.assertEqual([], cancels(on, False))  # on again by the driver
          cancels(on, True)
          self.assertEqual(5, len(cancels(on, False)))
          self.assertEqual([], cancels(on, True))  # engaged again


if __name__ == "__main__":
  unittest.main()
