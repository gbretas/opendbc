import unittest

from opendbc.car.gwm.tests.test_mk4_long_driver import DRIVER, REQ_BRAKE, REQ_GAS, REQ_IDLE, LongCtrlState, LongSim
from opendbc.car.gwm.tests.test_mk4_long_hold import REQ_HOLD, STOP_ACCEL, stop

START_GAS = 1007  # raw 1199


class TestMk4LongStart(unittest.TestCase):
  def _start(self, seconds=0.3, accel=0.3):
    """held at a stop, then openpilot asks to go for this long"""
    sim = LongSim()
    self.assertEqual(REQ_HOLD, stop(sim, 5.)[-1].request)
    return sim, sim.run(int(seconds * 100), LongCtrlState.pid, accel)

  def test_an_abandoned_start_keeps_the_gas_until_the_wheels_turn(self):
    # the planner is stopping again after 0.3 s, and longcontrol's accel goes down to stopAccel
    sim, cmds = self._start()
    self.assertEqual({REQ_GAS}, {cmd.request for cmd in cmds})
    self.assertEqual(START_GAS, cmds[-1].gas)
    for cmd in stop(sim, 1.2, accel=0.3):
      self.assertEqual((REQ_GAS, START_GAS, 0, False, False), cmd[:5])
    self.assertEqual({REQ_HOLD}, {cmd.request for cmd in stop(sim, 0.5, accel=STOP_ACCEL, kph=0.5)})  # turning: openpilot's stop counts
    self.assertEqual({REQ_HOLD}, {cmd.request for cmd in stop(sim, 0.5, accel=STOP_ACCEL)})

  def test_only_the_gas_floor(self):
    # openpilot's own gas from START_ACCEL up
    self.assertEqual(round(1. / 2. * 4577), self._start(accel=1.)[1][-1].gas)

  def test_1_5_s_at_most(self):
    sim, _ = self._start(seconds=0.25)
    requests = [cmd.request for cmd in stop(sim, 3., accel=0.3)]
    self.assertAlmostEqual(75, requests.index(REQ_HOLD), delta=1)
    self.assertEqual({REQ_HOLD}, set(requests[76:]))
    # still asking after it: openpilot's gas alone, and its stop counts at once
    sim, _ = self._start(seconds=2.)
    self.assertEqual({687}, {cmd.gas for cmd in sim.run(200, LongCtrlState.pid, 0.3)})
    self.assertEqual({REQ_HOLD}, {cmd.request for cmd in stop(sim, 0.5)})

  def test_a_flicker_is_no_start(self):
    for seconds, accel in ((0.04, 0.4), (0.24, 0.4), (1., 0.19)):
      with self.subTest(seconds=seconds, accel=accel):
        sim, _ = self._start(seconds, accel)
        self.assertEqual({REQ_HOLD}, {cmd.request for cmd in stop(sim, 0.5)})

  def test_a_brake_request_ends_it_at_once(self):
    for state, accel, request in ((LongCtrlState.pid, -0.51, REQ_BRAKE), (LongCtrlState.stopping, -1., REQ_HOLD)):
      with self.subTest(state=state):
        sim, _ = self._start()
        for cmd in sim.run(2, state, accel):
          self.assertEqual((request, 0), cmd[:2])
          self.assertGreater(cmd.brake, 0)
        self.assertEqual({REQ_HOLD}, {cmd.request for cmd in stop(sim, 0.5)})

  def test_the_driver_ends_it_in_the_same_step(self):
    for name, driver in DRIVER.items():
      with self.subTest(driver=name):
        sim, _ = self._start()
        for cmd in sim.run(2, LongCtrlState.pid, 0.3, **driver):
          self.assertEqual((REQ_IDLE, 0, 0), cmd[:3])
        self.assertEqual({(REQ_IDLE, 0, 0)}, {cmd[:3] for cmd in sim.run(4, active=False)})


if __name__ == "__main__":
  unittest.main()
