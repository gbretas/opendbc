import unittest

from opendbc.car import structs
from opendbc.car.gwm.carstate import CarState
from opendbc.car.gwm.mk4_stalk import MK4_STALK_HOLD_FRAMES, Mk4StalkGestures
from opendbc.car.gwm.values import CAR, GwmSafetyFlags

# GEAR_STALK_POSITION as the lever sends it
GENTLE, DETENT, REST, UP, FURTHER_UP = 0x4B, 0x5A, 0x0F, 0x2D, 0x3C
CODES = (REST, GENTLE, DETENT, UP, FURTHER_UP)


class TestMk4StalkGestures(unittest.TestCase):
  """carstate's per-step judgment of the DOWN gestures, fail-closed (narrower than the panda, gwm.h)."""

  def setUp(self):
    self.g = Mk4StalkGestures()
    self.step(REST)

  def step(self, *frames, brake=False, brake_last=None, cancel=False, gear_d=True, counters_ok=True):
    self.gentle, engage, self.held = self.g.update(frames, brake=brake, brake_last=brake if brake_last is None else brake_last,
                                                   cancel=cancel, gear_d=gear_d, counters_ok=counters_ok)
    return engage

  def test_gentle(self):
    # on the release, and only of a pull short of the detent
    for pull, gentle in (((GENTLE, REST), True), ((GENTLE, UP), False), ((GENTLE, DETENT, REST), False),
                         ((GENTLE, DETENT, GENTLE, REST), False), ((GENTLE, REST, DETENT), True), ((GENTLE, REST, REST), True)):
      for one_step in (True, False):
        with self.subTest(pull=pull, one_step=one_step):
          self.setUp()
          seen = False
          for frames in ([pull] if one_step else [(p,) for p in pull]):
            self.step(*frames)
            seen |= self.gentle
          self.assertEqual(gentle, seen)

  def test_gentle_needs_what_the_detent_does(self):
    for void in ({"brake": True}, {"gear_d": False}, {"cancel": True}, {"counters_ok": False}):
      with self.subTest(void=void):
        self.setUp()
        self.step(GENTLE)
        self.step(REST, **void)
        self.assertFalse(self.gentle)

  def _hold(self, n, **kwargs):
    return [i for i in range(1, n + 1) if self.step(DETENT, **kwargs) or self.held]

  def test_held(self):
    # the detent itself, then once after the hold
    self.assertEqual([1, MK4_STALK_HOLD_FRAMES], self._hold(5 * MK4_STALK_HOLD_FRAMES))
    self.step(REST)
    self.assertEqual([1], self._hold(MK4_STALK_HOLD_FRAMES - 1))
    self.step(REST)
    self.assertFalse(self.held)

  def test_not_held_once_interrupted(self):
    # what ends controls in the panda, which takes only a fresh detent
    for void in ({"brake": True}, {"gear_d": False}, {"cancel": True}, {"counters_ok": False}):
      with self.subTest(void=void):
        self.setUp()
        self._hold(10)
        self.step(DETENT, **void)
        self.assertEqual([], self._hold(2 * MK4_STALK_HOLD_FRAMES))

  def test_the_detent_is_the_only_engage(self):
    self.assertFalse(self.step(GENTLE))
    self.assertFalse(self.step(REST))  # a gentle DOWN short of the detent is nothing
    self.assertTrue(self.step(DETENT))
    self.assertFalse(self.step(REST))  # the detent gesture's own release is nothing
    self.assertTrue(self.step(GENTLE, DETENT, REST))  # a sweep through gentle to the detent is one detent

  def test_every_detent_is_a_fresh_event(self):
    # two detents in a row are two presses, however the steps split them; a held one is not
    self.assertTrue(self.step(DETENT, REST, DETENT))
    self.assertFalse(self.step(DETENT))
    self.assertTrue(self.step(GENTLE, DETENT))  # back to gentle and on to the detent again, still held

  def test_only_the_exact_detent_byte_is_a_detent(self):
    # 0xC7's CRC and counter go unchecked, so DOWN and FURTHER without their complements (0x5B, 0x7A, ...) or
    # FURTHER_UP (0x3C) are no detent, as in the panda
    for position in range(256):
      with self.subTest(position=hex(position)):
        self.setUp()
        self.step(GENTLE)
        self.assertEqual(position == DETENT, self.step(position, cancel=bool(position & 0x20)))

  def test_a_byte_the_lever_never_sends_is_no_release(self):
    # [brake, 5A] [5B] [5A]: the second 5A is still the detent pulled with the brake down. A byte the lever never sends
    # changes nothing; any of its own codes but the detent is a release (5A 4B 5A: two detents)
    for position in range(256):
      with self.subTest(position=hex(position)):
        self.setUp()
        self.step(GENTLE)
        self.assertFalse(self.step(DETENT, brake=True))
        self.assertFalse(self.step(position, cancel=bool(position & 0x20)))
        self.assertEqual(position in CODES and position != DETENT, self.step(DETENT))

  def test_a_gentle_pull_after_a_detent_changes_nothing(self):
    self.assertTrue(self.step(DETENT, REST, GENTLE, REST))

  def test_a_brake_anywhere_near_the_detent_engages_nothing(self):
    # the panda refuses a detent reached with the brake down; carstate is narrower: any pressed brake frame in the step,
    # or the brake still down at the end of the last one
    self.assertFalse(self.step(DETENT, brake=True, brake_last=False))
    self.step(REST, brake=True)
    self.assertFalse(self.step(DETENT, brake=False))  # pressed at the last step's end: released in this one
    self.assertTrue(self.step(REST, DETENT))

  def test_a_step_with_a_cancel_engages_nothing_and_ends_the_pull(self):
    self.assertFalse(self.step(DETENT, cancel=True))
    self.step(REST)
    self.step(GENTLE)
    self.assertFalse(self.step(GENTLE, cancel=True))
    self.assertFalse(self.step(DETENT))  # a canceled pull is over: carstate's rule (the panda re-arms on this edge)
    self.assertFalse(self.step(REST))

  def test_up_with_down_is_a_cancel_not_a_gesture(self):
    self.assertFalse(self.step(0x7A, cancel=True))
    self.assertFalse(self.step(REST))
    # a byte the lever never sends needs a valid release before the next pull
    self.step(0x6B, cancel=True)
    self.step(GENTLE)
    self.assertFalse(self.step(DETENT))
    self.step(REST)
    self.step(GENTLE)
    self.assertTrue(self.step(DETENT))

  def test_a_byte_the_lever_never_sends_starts_no_pull(self):
    # in D throughout, 0F 5B 5A stayed off but 4B 0F 5B 5A engaged on the gentle pull's
    # eligibility; a release ends the pull, so neither does
    for frames in ((REST, 0x5B, DETENT), (GENTLE, REST, 0x5B, DETENT)):
      with self.subTest(frames=frames):
        self.setUp()
        self.assertFalse(self.step(*frames))
        self.assertFalse(self.step(REST))
        self.assertTrue(self.step(GENTLE, DETENT))
    self.setUp()
    self.assertTrue(self.step(GENTLE, 0x5B, DETENT))  # inside a held pull it changes nothing

  def test_a_byte_the_lever_never_sends_cannot_hide_a_shift(self):
    # [N, 5B] [D] x4 [D, 5A] engaged: skipping 5B lost the shift's DOWN, so the 5A in D looked
    # like a fresh pull. A byte the lever never sends counts as DOWN held: the next pull needs a valid release
    for position in range(256):
      with self.subTest(position=hex(position)):
        self.setUp()
        self.step(position, gear_d=False, cancel=bool(position & 0x20))
        self.step(gear_d=False)
        for _ in range(3):
          self.step()
        self.assertEqual(position in (REST, UP, FURTHER_UP), self.step(DETENT))
        self.step(REST)
        self.assertTrue(self.step(GENTLE, DETENT))  # a valid release, then a fresh pull, always works

  def test_a_pull_with_a_step_out_of_d_counts_for_nothing(self):
    # DOWN is also the N->D shift; N in any step of the pull voids it, its first step included
    for first_step_in_d in (False, True):
      for end in (REST, DETENT):
        with self.subTest(first_step_in_d=first_step_in_d, end=end):
          self.setUp()
          self.step(GENTLE, gear_d=first_step_in_d)
          if first_step_in_d:
            self.step(GENTLE, gear_d=False)
          self.step(GENTLE)
          self.assertFalse(self.step(end))
    self.setUp()
    self.step(GENTLE)
    self.assertFalse(self.step(DETENT, gear_d=False))

  def test_an_event_keeps_its_own_pull_eligibility(self):
    # a fresh DOWN later in the step must not validate an earlier pull's event
    for void in ({"gear_d": False}, {"cancel": True}, {"counters_ok": False}):
      with self.subTest(void=void):
        self.setUp()
        self.step(GENTLE, **void)
        self.assertFalse(self.step(DETENT, REST, GENTLE))
        self.assertTrue(self.step(DETENT))  # the later pull is a valid one of its own

  def test_a_lever_or_brake_already_down_at_the_first_step_is_no_fresh_press(self):
    # before the first frame nothing is known, so a detent held from the start is no fresh detent, and the brake
    # may have been down at the end of the step before
    self.g = Mk4StalkGestures()
    self.assertFalse(self.step(DETENT))
    self.assertFalse(self.step(REST))
    self.assertTrue(self.step(DETENT))
    self.g = Mk4StalkGestures()
    self.assertFalse(self.step(REST, DETENT))

  def test_up_alone_releases_the_pull_without_a_gesture(self):
    # an UP frame ends DOWN: the release is in a cancel step, so nothing
    self.step(GENTLE)
    self.assertFalse(self.step(UP, cancel=True))


class TestMk4ButtonEnable(unittest.TestCase):
  ButtonType = structs.CarState.ButtonEvent.Type

  def _cs(self, flex=False):
    obj = CarState.__new__(CarState)
    obj.CP = structs.CarParams(carFingerprint=CAR.GWM_HAVAL_H6_MK4, pcmCruise=False,
                               safetyConfigs=[{"safetyParam": GwmSafetyFlags.FLEX_ENGAGE.value if flex else 0}])
    return obj

  def _be(self, typ, pressed):
    return type("BE", (), {"type": typ, "pressed": pressed})()

  def test_detent_press_enables(self):
    cs = self._cs()
    self.assertTrue(cs.update_button_enable([self._be(self.ButtonType.setCruise, True)]))
    self.assertFalse(cs.update_button_enable([self._be(self.ButtonType.setCruise, False)]))

  def test_selfdrived_decides_with_flex(self):
    self.assertFalse(self._cs(flex=True).update_button_enable([self._be(self.ButtonType.setCruise, True)]))

  def test_wheel_does_not_enable(self):
    cs = self._cs()
    for typ in (self.ButtonType.accelCruise, self.ButtonType.decelCruise):
      for pressed in (True, False):
        self.assertFalse(cs.update_button_enable([self._be(typ, pressed)]))

  def test_lkas_does_not_enable(self):
    cs = self._cs()
    self.assertFalse(cs.update_button_enable([self._be(self.ButtonType.lkas, True)]))


if __name__ == "__main__":
  unittest.main()
