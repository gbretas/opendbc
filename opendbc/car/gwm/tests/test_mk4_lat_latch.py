"""MK4 lateral hand-off latch (mk4_lat_latch.py): after a driver override, openpilot steers again only once the wheel is
handed back near center and still."""
import unittest

from opendbc.car.gwm.mk4_lat_latch import (Mk4LatLatch, MK4_LAT_ACTIVE_HAND_FRAMES, MK4_LAT_AGREE_HOLD_FRAMES, MK4_LAT_LC_GRAB,
                                           MK4_LAT_RETURN_DEG, OVERRIDE_HOLD_FRAMES)


class TestMk4LatLatch(unittest.TestCase):
  def setUp(self):
    self.L = Mk4LatLatch()
    self.wheel = 0.

  def run_frames(self, n, tq=0., rate=0., req=True, cmd=None, v=20., lc=0):
    """n frames at 100 Hz; rate in deg/s moves the wheel; cmd = openpilot's angle (default: agrees with the wheel)."""
    out = []
    for _ in range(n):
      self.wheel += rate * 0.01
      out.append(self.L.update(req, tq, self.wheel, self.wheel if cmd is None else cmd, v, lc))
    return out

  def grab(self):
    self.run_frames(1, tq=200)
    self.assertTrue(self.L.override_active)

  def test_engage_is_immediate(self):
    self.assertTrue(self.run_frames(1)[0])

  def test_disengaged_is_off(self):
    self.assertFalse(any(self.run_frames(100, req=False)))

  def test_hand_over_hand_corner_does_not_regrab(self):
    # route 201: the driver turns the corner by hand; the torque dips below 130 between hand moves and while unwinding
    self.run_frames(10)
    self.grab()
    out = []
    for _ in range(3):  # wind up to ~285 deg, hand over hand
      out += self.run_frames(40, tq=150, rate=50.) + self.run_frames(150, tq=40, rate=50.)
    out += self.run_frames(250, tq=20, rate=-100.)  # unwind on caster torque, past the 1 s hold
    self.assertFalse(any(out))
    self.assertTrue(self.L.return_wait)  # gwmLatState wheelReturning
    # back near center and still: openpilot steers again
    self.wheel = 10.
    out = self.run_frames(30)
    self.assertFalse(out[0])
    self.assertTrue(out[-1])
    self.assertFalse(self.L.return_wait)

  def test_hold_refreshes_while_the_driver_keeps_pushing(self):
    self.grab()
    out = self.run_frames(OVERRIDE_HOLD_FRAMES * 3, tq=150)  # straight wheel, long steady push
    out += self.run_frames(OVERRIDE_HOLD_FRAMES - 2)
    self.assertFalse(any(out))
    self.assertTrue(any(self.run_frames(5)))

  def test_highway_nudge_hands_back_after_the_hold(self):
    # a lane-change nudge: wheel near center, hand off after it -> 1 s hold, then openpilot again
    self.grab()
    out = self.run_frames(OVERRIDE_HOLD_FRAMES + 20, tq=60, v=100.)
    self.assertFalse(any(out[:OVERRIDE_HOLD_FRAMES - 1]))
    self.assertTrue(out[-1])

  def test_a_turn_made_before_engaging_stays_the_drivers(self):
    # the latch runs while disengaged: a push in a curve, then engage with the wheel still at 50 deg
    self.run_frames(1, tq=200, req=False)
    self.wheel = 50.
    self.assertFalse(any(self.run_frames(300)))
    self.wheel = MK4_LAT_RETURN_DEG - 5
    self.assertTrue(self.run_frames(20)[-1])

  def test_a_turn_openpilot_steers_is_not_dropped(self):
    self.assertTrue(all(self.run_frames(400, tq=50., rate=100.)))  # hands-off, to 400 deg
    self.assertGreater(self.wheel, MK4_LAT_RETURN_DEG)

  def test_highway_hand_still_steering_elsewhere_keeps_the_wheel(self):
    # overtake without blinker: the hand stays on (> 60) and openpilot still wants the old lane (command 5 deg away)
    self.grab()
    out = self.run_frames(OVERRIDE_HOLD_FRAMES * 3, tq=70, cmd=-5., v=100.)
    self.assertFalse(any(out))
    # same hand, openpilot now agrees with the wheel: the hold runs out as usual
    out = self.run_frames(OVERRIDE_HOLD_FRAMES + 5, tq=70, v=100.)
    self.assertTrue(out[-1])

  def test_highway_released_wheel_comes_back_even_if_it_disagrees(self):
    # no hand on the wheel: never wait for an agreement a free wheel cannot reach
    self.grab()
    out = self.run_frames(OVERRIDE_HOLD_FRAMES + 5, tq=20, cmd=-5., v=100.)
    self.assertTrue(out[-1])

  def test_city_active_hand_extends_the_hold(self):
    self.grab()
    self.run_frames(OVERRIDE_HOLD_FRAMES - 1, tq=0, v=20.)
    self.assertFalse(self.run_frames(1, tq=100, v=20.)[0])  # still pushing at the end of the hold
    out = self.run_frames(MK4_LAT_ACTIVE_HAND_FRAMES + 5, tq=0, v=20.)
    self.assertFalse(any(out[:MK4_LAT_ACTIVE_HAND_FRAMES - 2]))
    self.assertTrue(out[-1])

  def test_city_ignores_the_agreement_rule(self):
    # below 40 kph 3 deg is model jitter: a resting hand (60-80) with a disagreeing command does not hold the wheel
    self.grab()
    out = self.run_frames(OVERRIDE_HOLD_FRAMES + 5, tq=70, cmd=-5., v=20.)
    self.assertTrue(out[-1])

  def test_city_active_hand_never_shortens_a_longer_hold(self):
    self.grab()
    self.run_frames(10, tq=100, v=20.)  # active hand early in the 1 s hold: it must not cut the hold to 0.3 s
    out = self.run_frames(OVERRIDE_HOLD_FRAMES - 20, v=20.)
    self.assertFalse(any(out))

  def test_highway_firm_hand_that_agrees_hands_back(self):
    # >= 40 kph uses only the agreement rule: a hand at 100 with openpilot agreeing does not extend the hold
    self.grab()
    out = self.run_frames(OVERRIDE_HOLD_FRAMES + 5, tq=100, v=100.)
    self.assertTrue(out[-1])

  def test_lane_change_nudge_toward_the_blinker_is_not_a_takeover(self):
    # left lane change under way: a 180 push to the left (torque + = left) is the nudge, openpilot keeps steering
    self.assertTrue(all(self.run_frames(100, tq=180., v=80., lc=1)))
    self.assertFalse(self.L.override_active)

  def test_lane_change_hard_grab_still_takes_over(self):
    self.run_frames(1, tq=MK4_LAT_LC_GRAB + 10, v=80., lc=1)
    self.assertTrue(self.L.override_active)

  def test_lane_change_push_against_the_blinker_takes_over(self):
    self.run_frames(20, tq=-140., v=80., lc=1)
    self.assertTrue(self.L.override_active)

  def test_highway_release_after_a_correction_frees_the_wheel_at_most_half_a_second(self):
    # Fable review: the agreement rule used to reload the full 1 s, leaving the wheel free 1 s after the hand let go
    self.grab()
    self.run_frames(OVERRIDE_HOLD_FRAMES + 50, tq=70, cmd=-5., v=100.)  # long correction, hand still on
    out = self.run_frames(MK4_LAT_AGREE_HOLD_FRAMES + 5, tq=0., v=100.)  # hand off
    self.assertTrue(out[-1])
    self.assertLessEqual(out.index(True), MK4_LAT_AGREE_HOLD_FRAMES)


if __name__ == "__main__":
  unittest.main()
