"""openpilot steps its follow distance until it matches the one the camera shows on the cluster (CAR_DISTANCE_SELECTION), one
button release per step.
"""
import unittest

from opendbc.car import create_button_events
from opendbc.car.gwm.interface import CarInterface, append_button_events
from opendbc.car.gwm.values import CAR
from opendbc.car.structs import CarState

FARTHER = CarState.ButtonEvent.Type.gapAdjustCruise
CLOSER = CarState.ButtonEvent.Type.altButton2
CANCEL = CarState.ButtonEvent.Type.cancel


class TestAppendButtonEvents(unittest.TestCase):
  # the stalk-UP cancel reached openpilot as unknown/released -> controlsMismatch alarm
  def _ret(self):
    ret = CarState.new_message()
    ret.buttonEvents = create_button_events(1, 0, {1: CANCEL})
    return ret

  def test_carstate_buttons_survive_without_sync_pulse(self):
    ret = self._ret()
    append_button_events(ret, [])
    self.assertEqual([(b.type, b.pressed) for b in ret.buttonEvents], [(CANCEL, True)])

  def test_carstate_buttons_survive_with_sync_pulse(self):
    ret = self._ret()
    append_button_events(ret, create_button_events(1, 0, {1: FARTHER}))
    self.assertEqual([(b.type, b.pressed) for b in ret.buttonEvents], [(CANCEL, True), (FARTHER, True)])


class TestDistanceSync(unittest.TestCase):
  def _ci(self, car, bars=2):
    self.ci = CarInterface(CarInterface.get_non_essential_params(car))
    self.ci.distance_bars = bars

  def _run(self, dash, frames=300, react=True):
    """openpilot's side, on each release: the MK4 steps 1..4, the MK3 cycles its personality 3 -> 2 -> 1 -> 3. The releases sent."""
    releases = []
    self.ci.pcm_follow_distance = dash
    for _ in range(frames):
      for be in self.ci.distance_sync_events():
        if not be.pressed:
          releases.append(be.type)
          if react and self.ci.CP.carFingerprint == CAR.GWM_HAVAL_H6_MK4:
            self.ci.distance_bars += 1 if be.type == FARTHER else -1
          elif react:
            self.assertEqual(be.type, FARTHER)
            self.ci.distance_bars = (self.ci.distance_bars - 2) % 3 + 1
    return releases

  def test_mk4_steps_straight_to_each_dash(self):
    self._ci(CAR.GWM_HAVAL_H6_MK4)
    for dash, releases in ((1, [CLOSER]), (2, [FARTHER]), (4, [FARTHER] * 2), (1, [CLOSER] * 3), (3, [FARTHER] * 2)):
      self.assertEqual(self._run(dash), releases)
      self.assertEqual(self.ci.distance_bars, dash)

  def test_mk3_cycles_to_each_dash(self):
    self._ci(CAR.GWM_HAVAL_H6)
    for dash, bars in ((1, 1), (2, 2), (3, 3), (4, 3), (2, 2), (1, 1), (3, 3)):
      self._run(dash)
      self.assertEqual(self.ci.distance_bars, bars, dash)

  def test_sends_nothing_in_sync_nor_with_either_side_unknown(self):
    for dash, bars in ((2, 2), (0, 2), (1, 0)):
      self._ci(CAR.GWM_HAVAL_H6_MK4, bars)
      self.assertEqual(self._run(dash, react=False), [])

  def test_presses_are_rate_limited(self):
    # openpilot not reacting yet
    self._ci(CAR.GWM_HAVAL_H6_MK4)
    self.assertEqual(len(self._run(1, frames=100, react=False)), 100 // CarInterface.DISTANCE_SYNC_INTERVAL)


if __name__ == "__main__":
  unittest.main()
