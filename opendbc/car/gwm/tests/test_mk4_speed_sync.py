"""MK4 set-speed sync: the cluster shows the camera's own set speed (0x2AB passed through untouched), which only moves
5 km/h per wheel-scroll click. After openpilot raises its set speed on a gas-pedal release, UP clicks (0x254) are sent
to the camera until it catches up (route 1e8: the cluster kept the old value).
"""
import unittest
from types import SimpleNamespace

from opendbc.car.gwm import gwmcan
from opendbc.car.gwm.carcontroller import (CarController, MK4_SPEED_SYNC_GAP_FRAMES, MK4_SPEED_SYNC_MAX_CLICKS)
from opendbc.car.gwm.gwmcan import CanBus

ACTIVE, AVAILABLE, GAS_OVERRIDE = 0x1A, 0x12, 0x2A


def _cc(set_kph, long_active=True):
  hud = SimpleNamespace(setSpeed=set_kph / 3.6, speedVisible=True)
  return SimpleNamespace(longActive=long_active, hudControl=hud)


def _raw(cam_kph, state=ACTIVE):
  b = bytearray(64)
  b[18], b[22] = state, cam_kph
  return bytes(b)


class TestMk4SpeedSync(unittest.TestCase):
  def setUp(self):
    self.cc = CarController.__new__(CarController)
    self.cc.speed_sync_wait = 0
    self.cc.speed_sync_clicks = 0
    self.cc.speed_sync_armed = False
    self.cc.speed_sync_last_op = None
    self.cc.speed_sync_gas_recent = 0
    self.cam = 0
    self.clicks = 0

  def _run(self, op_kph, frames, state=ACTIVE, gas=False, long_active=True, react=True):
    """Camera steps to the next multiple of 5 one frame after each click."""
    for _ in range(frames):
      if self.cc.speed_sync_click(_cc(op_kph, long_active), _raw(self.cam, state), gas):
        self.clicks += 1
        if react:
          self.cam = (self.cam // 5 + 1) * 5

  def _synced(self, kph):
    self.cam = kph
    self._run(kph, 100)

  def _gas(self, kph):
    """overtake on the pedal; openpilot raises its set speed on the release frame (cruise.py)"""
    self._run(kph, 30, gas=True, long_active=False, state=GAS_OVERRIDE)

  def test_gas_raise_is_clicked_up(self):
    self._synced(60)
    self._gas(60)
    self._run(85, 2000)
    self.assertEqual((self.clicks, self.cam), (5, 85))

  def test_off_grid_camera_lands_on_grid(self):
    self._synced(34)
    self._gas(34)
    self._run(45, 2000)
    self.assertEqual((self.clicks, self.cam), (3, 45))  # 34 -> 35 -> 40 -> 45 (1e8 28:30: two clicks took 34 to 40)

  def test_driver_down_click_is_not_undone(self):
    # the camera drops 5 within ~0.1 s, openpilot ~0.5 s later (carstate stretches the click into a long press)
    self._synced(60)
    self.cam = 55
    self._run(60, 50)
    self._run(55, 500)
    self.assertEqual((self.clicks, self.cam), (0, 55))

  def test_driver_up_click_sends_nothing(self):
    self._synced(60)
    self.cam = 65
    self._run(60, 50)
    self._run(65, 500)
    self.assertEqual(self.clicks, 0)

  def test_driver_up_then_down_is_not_undone(self):
    # UP: camera 60 -> 65 first, openpilot 0.4 s later; DOWN 0.05 s after that: camera back to 60, openpilot ~0.5 s later
    self._synced(60)
    self.cam = 65
    self._run(60, 40)
    self._run(65, 5)
    self.cam = 60
    self._run(65, 50)
    self._run(60, 500)
    self.assertEqual((self.clicks, self.cam), (0, 60))

  def test_wheel_up_then_down_before_openpilot_follows(self):
    # Terra T1: UP at 0 s, DOWN at 0.45 s: the camera is back at 60 before openpilot's delayed UP reaches 65
    self._synced(60)
    self.cam = 65
    self._run(60, 25)
    self.cam = 60
    self._run(60, 25)
    self._run(65, 50)
    self._run(60, 500)
    self.assertEqual((self.clicks, self.cam), (0, 60))

  def test_wheel_up_during_a_sync_keeps_it_going(self):
    # Terra X2: gas raise 60 -> 100, camera caught up to 85, then the driver scrolls UP: camera +5 first, openpilot
    # 100 -> 105 ~0.5 s later; the sync must continue to 105
    self._synced(60)
    self._gas(60)
    self._run(100, MK4_SPEED_SYNC_GAP_FRAMES * 6)
    self.assertEqual(self.cam, 85)
    self.cam = 90
    self._run(100, 40)
    self._run(105, 2000)
    self.assertEqual(self.cam, 105)

  def test_engage_right_after_gas_while_disengaged_does_not_click(self):
    # Neon X3: accelerate on the gas while disengaged (set speed hidden), engage within the gas window at a higher
    # speed: the re-initialized set speed is not a gas raise
    self._synced(60)
    self._run(0, 100, gas=True, long_active=False, state=AVAILABLE)
    self._run(100, 500)
    self.assertEqual(self.clicks, 0)

  def test_set_speed_rise_without_gas_does_not_click(self):
    self._synced(60)
    self._run(85, 2000)
    self.assertEqual(self.clicks, 0)

  def test_rise_while_lat_only_does_not_click_on_engage(self):
    self._synced(60)
    self._run(85, 100, state=AVAILABLE, long_active=False)  # openpilot set speed rises while lat-only
    self._run(85, 1)                                         # first engaged frame still carries it
    self._run(60, 500)                                       # then the re-initialized set speed
    self.assertEqual(self.clicks, 0)

  def test_unset_set_speed_never_clicks(self):
    self._synced(60)
    self._gas(60)
    self._run(85, 1)
    self.cc.speed_sync_wait = 0
    self._run(255, 10)  # V_CRUISE_UNSET
    self.assertEqual(self.clicks, 0)

  def test_stale_set_speed_on_reengage_sends_nothing(self):
    self._run(100, 100, long_active=False)  # previous session's set speed while off
    self.cam = 60
    self._run(100, 2, state=ACTIVE)         # first engaged frames still carry it
    self._run(60, 500)
    self.assertEqual(self.clicks, 0)

  def test_low_speed_engage_sends_nothing(self):
    self.cam = 30
    self._run(25, 500)  # openpilot 25, camera floor 30
    self.assertEqual(self.clicks, 0)

  def test_only_while_engaged_and_camera_active(self):
    for kw in ({"gas": True}, {"long_active": False}, {"state": AVAILABLE}, {"state": GAS_OVERRIDE}):
      self.setUp()
      self._synced(60)
      self._gas(60)
      self._run(85, 500, **kw)
      self.assertEqual(self.clicks, 0, kw)

  def test_wheel_down_during_a_sync_keeps_syncing(self):
    # Neon S1: the camera drops 5 first, openpilot 0.5 s later; that lower target is no rise, but the camera is still behind
    self._synced(60)
    self._gas(60)
    self._run(100, MK4_SPEED_SYNC_GAP_FRAMES * 3)
    self.cam -= 5
    self._run(100, 50)
    self._run(95, 3000)
    self.assertEqual(self.cam, 95)

  def test_gas_tap_during_a_sync_keeps_syncing(self):
    # Neon S1: longActive comes back a frame or two after the pedal; those frames must not drop the sync
    self._synced(60)
    self._gas(60)
    self._run(100, MK4_SPEED_SYNC_GAP_FRAMES * 3)
    self._run(100, 50, gas=True, long_active=False, state=GAS_OVERRIDE)
    self._run(100, 2, long_active=False)
    self._run(100, 3000)
    self.assertEqual(self.cam, 100)

  def test_clicks_are_spaced(self):
    self._synced(30)
    self._gas(30)
    self._run(145, MK4_SPEED_SYNC_GAP_FRAMES * 4)
    self.assertLessEqual(self.clicks, 3)

  def test_gives_up_if_the_camera_ignores_clicks(self):
    self._synced(60)
    self._gas(60)
    self._run(100, MK4_SPEED_SYNC_GAP_FRAMES * (MK4_SPEED_SYNC_MAX_CLICKS + 10), react=False)
    self.assertEqual(self.clicks, MK4_SPEED_SYNC_MAX_CLICKS)

  def test_click_frame(self):
    addr, dat, bus = gwmcan.create_speed_up_click_mk4(CanBus(None, fingerprint={0: {}, 1: {}, 2: {}}))
    self.assertEqual((addr, dat, bus), (0x254, bytes([0, 0, 0x10, 0, 0, 0, 0, 0]), 2))


if __name__ == "__main__":
  unittest.main()
