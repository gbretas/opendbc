import unittest

from opendbc.car.gwm.tests.test_mk4_long_driver import LongCtrlState, LongSim


class TestMk4SpeedReal(unittest.TestCase):
  def test_the_cameras_last_speed_is_kept_through_a_stop(self):
    # the camera's ACC gives up during the stop: BRAKE_OR_GAS_REQ 25 -> 4 and SPEED_REAL 0
    sim = LongSim()
    sim.run(10, LongCtrlState.pid, 0.5, kph=36., camera_speed=47)
    held = sim.run(300, LongCtrlState.stopping, -0.75, camera_request=4, camera_speed=0)
    self.assertEqual({47}, {cmd.speed_real for cmd in held})
    self.assertEqual({28}, {cmd.speed_real for cmd in sim.run(4, LongCtrlState.pid, 0.5, camera_speed=28)})

  def test_untouched_while_inactive(self):
    sim = LongSim()
    sim.run(10, LongCtrlState.pid, 0.5, kph=36., camera_speed=47)
    self.assertEqual({0}, {cmd.speed_real for cmd in sim.run(4, active=False, camera_speed=0)})
    self.assertEqual({0}, {cmd.speed_real for cmd in sim.run(2, LongCtrlState.stopping, -0.75, brake=True, camera_speed=0)})


if __name__ == "__main__":
  unittest.main()
