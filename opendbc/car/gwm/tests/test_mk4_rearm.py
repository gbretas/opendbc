"""MK4 EPS re-arm (mk4_rearm.py): alone, and through CarInterface with the panda checking every STEER_CMD sent."""
import unittest

from typing import cast

from opendbc.can.packer import CANPacker
from opendbc.car import gen_empty_fingerprint, structs
from opendbc.car.gwm.carcontroller import CarController
from opendbc.car.gwm.interface import CarInterface, MK4_EPS_FAULT_FRAMES
from opendbc.car.gwm.mk4_rearm import MAX_ATTEMPTS, QUIET_FRAMES, RECOVERED_FRAMES, RELEASE_FRAMES, STUCK_FRAMES, Mk4EpsRearm
from opendbc.car.gwm.values import CAR, CarControllerParams
from opendbc.car.lateral import get_max_angle_vm
from opendbc.car.structs import CarParams
from opendbc.safety.tests.libsafety import libsafety_py


def releases(out):
  return sum(a and not b for a, b in zip(out, out[1:], strict=False))


class TestMk4EpsRearm(unittest.TestCase):
  def setUp(self):
    self.R = Mk4EpsRearm()
    self.run_frames(QUIET_FRAMES)

  def run_frames(self, n, engaged=True, lat=True, obeying=True, driver=False):
    return [self.R.update(engaged, lat, obeying, driver) for _ in range(n)]

  def test_obeying_never_releases(self):
    self.assertTrue(all(self.run_frames(1000)))

  def test_refused_releases_once_and_asks_again(self):
    self.assertTrue(all(self.run_frames(STUCK_FRAMES - 1, obeying=False)))
    out = self.run_frames(RELEASE_FRAMES + 1, obeying=False)
    self.assertEqual(out, [False] * RELEASE_FRAMES + [True])
    self.assertTrue(all(self.run_frames(1000)))

  def test_gives_up_after_max_attempts(self):
    out = self.run_frames((STUCK_FRAMES + RELEASE_FRAMES) * (MAX_ATTEMPTS + 5), obeying=False)
    self.assertEqual(releases(out), MAX_ATTEMPTS)
    self.assertTrue(self.R.gave_up)
    self.assertTrue(out[-1])

  def test_a_short_recovery_does_not_give_the_attempts_back(self):
    out = []
    for _ in range(MAX_ATTEMPTS + 3):
      out += self.run_frames(STUCK_FRAMES + RELEASE_FRAMES, obeying=False) + self.run_frames(RECOVERED_FRAMES - 10)
    self.assertEqual(releases(out), MAX_ATTEMPTS)
    self.run_frames(RECOVERED_FRAMES)
    self.assertEqual(releases(self.run_frames(STUCK_FRAMES + 5, obeying=False)), 1)

  def test_a_new_engagement_starts_over(self):
    self.run_frames(1000, obeying=False)
    self.run_frames(1, engaged=False, lat=False, obeying=False)
    self.assertFalse(self.R.gave_up)
    self.assertEqual(releases(self.run_frames(1000, obeying=False)), MAX_ATTEMPTS)

  def test_the_driver_holds_it_off(self):
    self.assertTrue(all(self.run_frames(500, obeying=False, driver=True)))
    self.assertTrue(all(self.run_frames(QUIET_FRAMES - 1, obeying=False)))
    self.assertFalse(self.run_frames(1, obeying=False)[0])

  def test_the_driver_during_a_release_keeps_the_wheel(self):
    self.run_frames(STUCK_FRAMES + 5, obeying=False)
    self.assertFalse(any(self.run_frames(500, obeying=False, driver=True)))
    self.assertEqual(self.run_frames(QUIET_FRAMES, obeying=False), [False] * (QUIET_FRAMES - 1) + [True])

  def test_never_asks_when_the_latch_does_not(self):
    for refused in (0, STUCK_FRAMES - 1, STUCK_FRAMES + 5):  # idle, about to release, releasing
      self.run_frames(refused, obeying=False)
      self.assertFalse(any(self.run_frames(200, lat=False, obeying=False)))
      # the latch's own drop was a release: the count starts over with its request
      self.assertTrue(all(self.run_frames(STUCK_FRAMES - 1, obeying=False)))
      self.run_frames(RECOVERED_FRAMES)


class TestMk4EpsRearmEndToEnd(unittest.TestCase):
  """The EPS stops following (refuse()) until the request has been off for 0.3 s, or for good; the wheel then drifts to 0."""
  PLAN = 8.

  def setUp(self):
    CP = CarInterface.get_params(CAR.GWM_HAVAL_H6_MK4, gen_empty_fingerprint(), [], True, False, False)
    self.CI = CarInterface(CP)
    self.CC = cast(CarController, self.CI.CC)
    self.packer = CANPacker('gwm_haval_h6_mk4_generated')
    self.panda = libsafety_py.libsafety
    self.panda.set_safety_hooks(CarParams.SafetyModel.gwm, CP.safetyConfigs[-1].safetyParam)
    self.panda.init_tests()
    self.t = 0
    self.wheel = self.PLAN
    self.drift = 0.1  # deg per 20 ms toward 0 while nothing steers
    self.kph = 60.
    self.refusing, self.for_good, self.idle = False, False, 0
    self.sent: list[tuple[bool, float, float]] = []  # (request, angle, wheel) per STEER_CMD
    self.ret = structs.CarState()
    self.step(lat=False)
    self.step(20, lat=False)
    self.panda.set_controls_allowed(True)
    self.step(100)
    self.assertTrue(self.requests()[-1])

  def refuse(self, for_good=False):
    self.refusing, self.for_good, self.sent = True, for_good, []

  def requests(self):
    return [r for r, _, _ in self.sent]

  def step(self, n=1, tq=0., brake=0, up=0, lat=True, plan=None):
    """n card steps (100 Hz) at self.kph. The panda drops controls on the brake or UP by itself; lat is CC.latActive."""
    for _ in range(n):
      self.t += 10_000_000
      c = (self.t // 10_000_000) % 15
      angle = round(self.wheel, 1)
      frames = [self.packer.make_can_msg(name, 0, values) for name, values in (
        ("RX_STEER_RELATED", {"A_RX_STEER_REQUESTED": 1 if self.sent and self.sent[-1][0] and not self.refusing else 2, "B_RX_DRIVER_TORQUE": tq}),
        ("STEER_AND_AP_STALK", {"STEERING_ANGLE": abs(angle), "STEERING_DIRECTION": int(angle < 0), "COUNTER": c}),
        ("WHEEL_SPEEDS", {**{f"{w}_WHEEL_SPEED": self.kph for w in ("FRONT_LEFT", "FRONT_RIGHT", "REAR_LEFT", "REAR_RIGHT")}, "COUNTER": c, "REAR_COUNTER": c}),
        ("BRAKE2", {"PEDAL_BRAKE_PRESSED": brake}),
        ("GEAR_STALK", {"GEAR_STALK_POSITION": 0x2D if up else 0x0F}),
      )]
      camera = []
      if self.t % 20_000_000 == 0:  # 50 Hz, the freshness value and MAC in the last 8 bytes
        camera = [(0x12B, bytes(56) + self.t.to_bytes(8, "big"), 2)]
      self.panda.set_timer((self.t // 1000) & 0xFFFFFFFF)
      for addr, dat, bus in frames:
        self.panda.safety_rx_hook(libsafety_py.make_CANPacket(addr, bus, dat))
      allowed = self.panda.get_controls_allowed()
      self.ret = self.CI.update([(self.t, frames + camera)])
      CC = structs.CarControl.new_message()
      CC.enabled = CC.latActive = lat
      CC.actuators.steeringAngleDeg = self.PLAN if plan is None else plan
      out = [dat for addr, dat, _ in self.CI.apply(CC.as_reader(), self.t)[1] if addr == 0x12B]
      self.assertEqual([dat[56:] for dat in out], [dat[56:] for _, dat, _ in camera])  # each camera frame once
      for dat in out:
        request = dat[21] == 0x3F
        cmd = ((dat[17] << 6) | (dat[18] >> 2)) / 10 - 779.6
        self.assertTrue(self.panda.safety_tx_hook(libsafety_py.make_CANPacket(0x12B, 0, dat)), (allowed, request, cmd, angle))
        self.sent.append((request, cmd, angle))
        self.idle = 0 if request else self.idle + 1
        if self.idle >= 14 and not self.for_good:
          self.refusing = False
        if request and not self.refusing:
          self.wheel += 0.24 * (cmd - self.wheel)
        else:
          self.wheel -= self.drift * (1 if self.wheel > 0 else -1)

  def test_refused_then_followed_again(self):
    self.refuse()
    self.step(300)
    self.assertEqual(releases(self.requests()), 1)
    self.assertEqual(self.requests().count(False), RELEASE_FRAMES // 2)
    self.assertAlmostEqual(self.wheel, self.PLAN, delta=0.3)
    self.assertFalse(self.ret.steerFaultTemporary)

  def test_no_angle_jump(self):
    # the panda took every frame (step()); a request starts at the measured wheel, also with it turning back at 50 deg/s
    step = CarControllerParams.MK4_ANGLE_RATE_HIGH + 0.1 + 1e-6  # and the CAN resolution
    for plan, drift in ((self.PLAN, 0.1), (self.PLAN, 1.), (-self.PLAN, 0.1), (60., 1.)):
      with self.subTest(plan=plan, drift=drift):
        self.setUp()
        self.drift = drift
        self.refuse()
        self.step(300, plan=plan)
        pairs = list(zip(self.sent, self.sent[1:], strict=False))
        back = [abs(cmd - wheel) for (before, _, _), (now, cmd, wheel) in pairs if now and not before]
        self.assertEqual(len(back), 1)
        self.assertLessEqual(back[0], CarControllerParams.MK4_ANGLE_ERROR_MAX_NOT_OBEYING + 0.1 + 1e-6)
        self.assertLessEqual(max(abs(cmd - last) for (_, last, _), (now, cmd, _) in pairs if now), step)
        self.assertLess(max(abs(cmd - wheel) for now, cmd, wheel in self.sent if not now), 0.01)

  def test_engage_in_a_tight_curve(self):
    # past openpilot's lateral accel limit, short of the panda's, which took every frame (step())
    for kph in (60., 90., 120.):
      with self.subTest(kph=kph):
        self.setUp()
        self.kph, self.drift = kph, 0.
        self.wheel = 1.15 * get_max_angle_vm(kph / 3.6, self.CC.VM, CarControllerParams)
        self.step(20, lat=False)
        self.sent = []
        self.step(300, plan=0.)
        self.assertTrue(all(self.requests()))
        self.assertLess(self.wheel, 1.)

  def test_a_hand_on_the_wheel_is_left_alone(self):
    # below the latch's 130: the request stays as it was, nothing is dropped nor asked for again
    self.step(10, tq=100)
    self.refuse()
    self.step(300, tq=100)
    self.assertTrue(all(self.requests()))
    self.assertFalse(self.CC.lat_latch.override_active)

  def test_a_hand_during_a_release_keeps_the_wheel(self):
    self.refuse()
    self.step(STUCK_FRAMES + 10)
    self.assertFalse(self.requests()[-1])
    self.sent = []
    self.step(200, tq=100)
    self.assertFalse(any(self.requests()))
    self.step(QUIET_FRAMES + 2)
    self.assertTrue(self.requests()[-1])

  def test_a_grab_during_a_release_is_the_latchs(self):
    self.refuse()
    self.step(STUCK_FRAMES + 10)
    self.step(tq=250)
    self.assertTrue(self.CC.lat_latch.override_active)
    self.sent = []
    self.step(90)
    self.assertFalse(any(self.requests()))  # the latch's 1 s hold, not the re-arm's 0.3 s
    self.step(200)
    self.assertEqual(releases(self.requests()), 0)
    self.assertTrue(self.requests()[-1])

  def test_brake_and_stalk_up_during_a_release(self):
    # CC.latActive follows a few steps later: nothing is asked for in between
    for off in ({"brake": 1}, {"up": 1}):
      with self.subTest(off=off):
        self.setUp()
        self.refuse()
        self.step(STUCK_FRAMES + RELEASE_FRAMES - 4)
        self.sent = []
        self.step(5, **off)
        self.step(5)
        self.step(100, lat=False)
        self.assertFalse(any(self.requests()))

  def test_brake_and_stalk_up_end_the_request_in_the_same_step(self):
    # step() has the panda, which ends controls on that frame, take every one of ours: the EPS misses none
    for off in ({"brake": 1}, {"up": 1}):
      with self.subTest(off=off):
        self.setUp()
        self.sent = []
        self.step(4, **off)
        self.assertEqual([False] * 2, self.requests())

  def test_disengage_during_a_release(self):
    self.refuse()
    self.step(STUCK_FRAMES + 10)
    self.sent = []
    self.step(100, lat=False)
    self.assertFalse(any(self.requests()))
    self.step(3)
    self.assertTrue(self.requests()[-1])  # engaged again: no leftover release

  def test_refused_for_good(self):
    # MAX_ATTEMPTS releases, then the request just stays on
    self.refuse(for_good=True)
    self.step(1500)
    self.assertEqual(releases(self.requests()), MAX_ATTEMPTS)
    self.assertTrue(self.requests()[-1])
    self.assertTrue(self.CC.eps_rearm.gave_up)

  def test_the_releases_do_not_delay_the_warning(self):
    # steerFaultTemporary counts through them: MK4_EPS_FAULT_FRAMES of refusal more than 3 deg off the plan
    self.refuse(for_good=True)
    self.wheel = 0.
    self.step(3)
    self.step(MK4_EPS_FAULT_FRAMES - 5)
    self.assertFalse(self.ret.steerFaultTemporary)
    self.assertGreater(releases(self.requests()), 0)
    self.step(5)
    self.assertTrue(self.ret.steerFaultTemporary)

  def test_refused_for_good_on_the_plan_warns_too(self):
    # 2 deg off is no MK4_ANGLE_TRACK_ERR: only the re-arm giving up tells the driver, once the hands are off
    self.refuse(for_good=True)
    self.drift = 0.
    self.step(400, plan=self.wheel - 2.)
    self.assertTrue(self.CC.eps_rearm.gave_up)
    self.assertTrue(self.ret.steerFaultTemporary)
    self.step(20, lat=False)
    self.assertFalse(self.ret.steerFaultTemporary)


if __name__ == "__main__":
  unittest.main()
