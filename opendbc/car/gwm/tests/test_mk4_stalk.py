import unittest

from opendbc.car.gwm.mk4_stalk import Mk4StalkGestures, mk4_stalk_cancel

# GEAR_STALK_POSITION as the lever sends it (route fa)
GENTLE, DETENT, REST, UP, FURTHER_UP = 0x4B, 0x5A, 0x0F, 0x2D, 0x3C
CODES = (REST, GENTLE, DETENT, UP, FURTHER_UP)


class TestMk4StalkGestures(unittest.TestCase):
  """carstate's per-step judgment of the DOWN gestures, fail-closed (narrower than the panda, gwm.h)."""

  def setUp(self):
    self.g = Mk4StalkGestures()
    self.step(REST)

  def step(self, *frames, brake=False, brake_last=None, cancel=False, gear_d=True, moving=True, counters_ok=True):
    return self.g.update(frames, brake=brake, brake_last=brake if brake_last is None else brake_last, cancel=cancel,
                         gear_d=gear_d, moving=moving, counters_ok=counters_ok)

  def test_the_detent_is_the_only_gesture(self):
    self.assertIsNone(self.step(GENTLE))
    self.assertIsNone(self.step(REST))  # a gentle DOWN short of the detent is nothing
    self.assertEqual("acc", self.step(DETENT))
    self.assertIsNone(self.step(REST))  # the detent gesture's own release is nothing
    self.assertEqual("acc", self.step(GENTLE, DETENT, REST))  # a sweep through gentle to the detent is one detent

  def test_every_detent_is_a_fresh_event(self):
    # Terra T8: two detents in a row are two presses, however the steps split them; a held one is not
    self.assertEqual("acc", self.step(DETENT, REST, DETENT))
    self.assertIsNone(self.step(DETENT))
    self.assertEqual("acc", self.step(GENTLE, DETENT))  # back to gentle and on to the detent again, still held

  def test_only_the_exact_detent_byte_is_a_detent(self):
    # Astra: 0xC7's CRC and counter go unchecked, so DOWN and FURTHER without their complements (0x5B, 0x7A, ...) or
    # FURTHER_UP (0x3C) are no detent, as in the panda
    for position in range(256):
      with self.subTest(position=hex(position)):
        self.setUp()
        self.step(GENTLE)
        self.assertEqual("acc" if position == DETENT else None, self.step(position, cancel=bool(position & 0x20)))

  def test_a_byte_the_lever_never_sends_is_no_release(self):
    # Astra (round 4 confirmation): [brake, 5A] [5B] [5A] made the second 5A a fresh detent with the brake up. A byte
    # the lever never sends changes nothing; any of its own codes but the detent is a release (5A 4B 5A: two detents)
    for position in range(256):
      with self.subTest(position=hex(position)):
        self.setUp()
        self.step(GENTLE)
        self.assertEqual("lat", self.step(DETENT, brake=True, brake_last=True))
        self.assertIsNone(self.step(position, cancel=bool(position & 0x20)))
        want = "acc" if position in CODES and position != DETENT else None
        self.assertEqual(want, self.step(DETENT))

  def test_a_gentle_pull_after_a_detent_changes_nothing(self):
    self.assertEqual("acc", self.step(DETENT, REST, GENTLE, REST))

  def test_a_brake_anywhere_near_the_detent_is_steering_only(self):
    # the panda authorizes ACC only on a detent reached with the brake up; carstate is narrower: any pressed brake
    # frame in the step, or the brake still down at the end of the last one, keeps the detent steering only
    self.assertEqual("lat", self.step(DETENT, brake=True, brake_last=False))
    self.step(REST, brake=True)
    self.assertEqual("lat", self.step(DETENT, brake=False))  # pressed at the last step's end: released in this one
    self.assertEqual("acc", self.step(REST, DETENT))

  def test_a_step_with_a_cancel_engages_nothing_and_ends_the_pull(self):
    self.assertIsNone(self.step(DETENT, cancel=True))
    self.step(REST)
    self.step(GENTLE)
    self.assertIsNone(self.step(GENTLE, cancel=True))
    self.assertIsNone(self.step(DETENT))  # a canceled pull is over: carstate's rule (the panda re-arms on this edge)
    self.assertIsNone(self.step(REST))

  def test_up_with_down_is_a_cancel_not_a_gesture(self):
    self.assertIsNone(self.step(0x7A, cancel=True))
    self.assertIsNone(self.step(REST))
    # a byte the lever never sends needs a valid release before the next pull
    self.step(0x6B, cancel=True)
    self.step(GENTLE)
    self.assertIsNone(self.step(DETENT))
    self.step(REST)
    self.step(GENTLE)
    self.assertEqual("acc", self.step(DETENT))

  def test_a_byte_the_lever_never_sends_starts_no_pull(self):
    # Astra (confirmation 3): moving in D throughout, 0F 5B 5A stayed off but 4B 0F 5B 5A engaged on the gentle pull's
    # eligibility; a release ends the pull, so neither does
    for frames in ((REST, 0x5B, DETENT), (GENTLE, REST, 0x5B, DETENT)):
      with self.subTest(frames=frames):
        self.setUp()
        self.assertIsNone(self.step(*frames))
        self.assertIsNone(self.step(REST))
        self.assertEqual("acc", self.step(GENTLE, DETENT))
    self.setUp()
    self.assertEqual("acc", self.step(GENTLE, 0x5B, DETENT))  # inside a held pull it changes nothing

  def test_a_byte_the_lever_never_sends_cannot_hide_a_shift(self):
    # Astra (confirmation 2): [N, 5B] [D] x4 [D, 5A] engaged: skipping 5B lost the shift's DOWN, so the 5A in D looked
    # like a fresh pull. A byte the lever never sends counts as DOWN held: the next pull needs a valid release
    for position in range(256):
      with self.subTest(position=hex(position)):
        self.setUp()
        self.step(position, gear_d=False, cancel=bool(position & 0x20))
        self.step(gear_d=False)
        for _ in range(3):
          self.step()
        want = "acc" if position in (REST, UP, FURTHER_UP) else None
        self.assertEqual(want, self.step(DETENT))
        self.step(REST)
        self.assertEqual("acc", self.step(GENTLE, DETENT))  # a valid release, then a fresh pull, always works

  def test_a_pull_with_a_step_out_of_d_counts_for_nothing(self):
    # Terra T13 / Astra: DOWN is also the N->D shift; N in any step of the pull voids it, its first step included
    for first_step_in_d in (False, True):
      for end in (REST, DETENT):
        with self.subTest(first_step_in_d=first_step_in_d, end=end):
          self.setUp()
          self.step(GENTLE, gear_d=first_step_in_d)
          if first_step_in_d:
            self.step(GENTLE, gear_d=False)
          self.step(GENTLE)
          self.assertIsNone(self.step(end))
    self.setUp()
    self.step(GENTLE)
    self.assertIsNone(self.step(DETENT, gear_d=False))

  def test_a_pull_with_a_step_at_a_stop_counts_for_nothing(self):
    # car_events lets steering engage with a foot on the brake only because no gesture fires below 0.5 m/s: a stop
    # at the start of the pull, at its detent (Astra: [G][V0][F][R]) or in between voids it
    self.step(GENTLE, moving=False)
    self.assertIsNone(self.step(DETENT))
    self.assertIsNone(self.step(REST))
    self.step(GENTLE)
    self.assertIsNone(self.step(DETENT, moving=False))
    self.assertIsNone(self.step(REST))
    self.step(GENTLE)
    self.step(GENTLE, moving=False)
    self.assertIsNone(self.step(DETENT))
    self.step(REST)
    self.assertEqual("acc", self.step(GENTLE, DETENT))  # a fresh pull, moving throughout

  def test_an_event_keeps_its_own_pull_eligibility(self):
    # Astra / Neon / Terra T18: a fresh DOWN later in the step must not validate an earlier pull's event
    for void in ({"moving": False}, {"gear_d": False}, {"cancel": True}, {"counters_ok": False}):
      with self.subTest(void=void):
        self.setUp()
        self.step(GENTLE, **void)
        self.assertIsNone(self.step(DETENT, REST, GENTLE))
        self.assertEqual("acc", self.step(DETENT))  # the later pull is a valid one of its own

  def test_a_lever_or_brake_already_down_at_the_first_step_is_no_fresh_press(self):
    # Neon: before the first frame nothing is known, so a detent held from the start is no fresh detent, and the brake
    # may have been down at the end of the step before
    self.g = Mk4StalkGestures()
    self.assertIsNone(self.step(DETENT))
    self.assertIsNone(self.step(REST))
    self.assertEqual("acc", self.step(DETENT))
    self.g = Mk4StalkGestures()
    self.assertEqual("lat", self.step(REST, DETENT))

  def test_up_alone_releases_the_pull_without_a_gesture(self):
    # an UP frame ends DOWN: the release is in a cancel step, so nothing
    self.step(GENTLE)
    self.assertIsNone(self.step(UP, cancel=True))


class TestMk4StalkCancel(unittest.TestCase):
  def test_any_up_cancels(self):
    # route 1b9 @732 s: a light UP tap set only GEAR_STALK.STALK_UP and openpilot stayed engaged
    self.assertTrue(mk4_stalk_cancel(ap_cancel=False, stalk_up=True))
    self.assertTrue(mk4_stalk_cancel(ap_cancel=True, stalk_up=True))
    self.assertTrue(mk4_stalk_cancel(ap_cancel=True, stalk_up=False))
    self.assertFalse(mk4_stalk_cancel(ap_cancel=False, stalk_up=False))


class TestMk4ButtonEnable(unittest.TestCase):
  @classmethod
  def setUpClass(cls):
    try:
      from opendbc.car.gwm.carstate import CarState
      from opendbc.car import structs
    except ImportError as e:
      raise unittest.SkipTest(str(e)) from e
    cls.CarState = CarState
    cls.ButtonType = structs.CarState.ButtonEvent.Type

  def _cs(self):
    obj = self.CarState.__new__(self.CarState)
    obj.CP = type("CP", (), {"pcmCruise": False})()
    return obj

  def _be(self, typ, pressed):
    return type("BE", (), {"type": typ, "pressed": pressed})()

  def test_detent_press_enables(self):
    cs = self._cs()
    self.assertTrue(cs.update_button_enable([self._be(self.ButtonType.setCruise, True)]))
    self.assertFalse(cs.update_button_enable([self._be(self.ButtonType.setCruise, False)]))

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
