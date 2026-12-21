import unittest

from opendbc.car.gwm.tests.test_mk4_long_driver import DRIVER, REQ_BRAKE, REQ_GAS, REQ_IDLE, LongCtrlState, LongSim

REQ_HOLD = 25
STOP_ACCEL = -0.75  # interface.py


def stop(sim, seconds, accel=0., kph=0.):
  """longcontrol's stopping state: from the last accel down to stopAccel at 1 m/s^3"""
  out = []
  for _ in range(int(seconds * 100)):
    accel = accel if accel <= STOP_ACCEL else min(accel, 0.) - 0.01
    out += sim.step(LongCtrlState.stopping, accel, kph=kph)
  return out


class TestMk4LongHold(unittest.TestCase):
  def test_ramps_to_the_stock_hold_and_stays(self):
    hold = stop(LongSim(), 60.)
    for cmd in hold:
      self.assertEqual((REQ_HOLD, 0, True, True), (cmd.request, cmd.gas, cmd.standstill, cmd.brake_state))
    brake = [cmd.brake for cmd in hold]
    self.assertEqual(1, brake[0])
    self.assertTrue(all(0 <= b - a <= 1 for a, b in zip(brake, brake[1:], strict=False)))
    self.assertEqual({40}, set(brake[200:]))  # 4 s

  def test_never_brakes_less_than_before_nor_more_than_the_stock_hold(self):
    for accel, first in ((-0.5, 10), (-1., 19), (-2., 38), (-3.5, 40)):
      with self.subTest(accel=accel):
        sim = LongSim()
        self.assertEqual(REQ_BRAKE, sim.run(4, LongCtrlState.pid, accel)[-1].request)
        brake = [cmd.brake for cmd in stop(sim, 5., accel)]
        self.assertAlmostEqual(first, brake[0], delta=1)
        self.assertEqual(brake, sorted(brake))
        self.assertEqual(40, brake[-1])

  def test_only_a_stopping_openpilot_at_a_standstill_holds(self):
    self.assertEqual({REQ_BRAKE}, {cmd.request for cmd in stop(LongSim(), 1., kph=3.6)})
    self.assertEqual({REQ_BRAKE}, {cmd.request for cmd in LongSim().run(10, LongCtrlState.pid, -0.75)})

  def test_a_start_or_a_brake_request_ends_it_at_once(self):
    for accel, expected in ((0.3, (REQ_GAS, 687, 0)), (-1., (REQ_BRAKE, 0, 19))):
      with self.subTest(accel=accel):
        sim = LongSim()
        stop(sim, 5.)
        for cmd in sim.run(2, LongCtrlState.pid, accel):
          self.assertEqual(expected, cmd[:3])
          self.assertFalse(cmd.standstill and accel > 0)
          self.assertEqual(accel < 0, cmd.brake_state)

  def test_the_driver_ends_it_in_the_same_step(self):
    for name, driver in DRIVER.items():
      with self.subTest(driver=name):
        sim = LongSim()
        self.assertEqual(REQ_HOLD, stop(sim, 5.)[-1].request)
        for cmd in sim.run(2, LongCtrlState.stopping, STOP_ACCEL, **driver):
          self.assertEqual((REQ_IDLE, 0, 0), cmd[:3])

  def test_ramps_again_after_a_gas_press(self):
    sim = LongSim()
    stop(sim, 5.)
    sim.run(10, active=False, gas=True)
    self.assertEqual(1, stop(sim, 1.)[0].brake)


if __name__ == "__main__":
  unittest.main()
