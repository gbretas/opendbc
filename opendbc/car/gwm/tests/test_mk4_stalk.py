import unittest

from opendbc.car.gwm.mk4_stalk import BRAKE2, GEAR_STALK, WHEEL_SPEEDS, Mk4StalkMirror, mk4_stalk_cancel


def _speed(m, ms):
  raw = int(ms * 3.6 / 0.05924739 + 0.5)
  dat = bytearray(64)
  for i in (1, 3, 41, 43):
    dat[i], dat[i + 1] = raw >> 8, raw & 0xFF
  m.frame(WHEEL_SPEEDS, bytes(dat))


def _brake(m, pressed):
  dat = bytearray(64)
  dat[1] = 0x08 if pressed else 0
  m.frame(BRAKE2, bytes(dat))


def _stalk(m, down=False, further=False, up=False):
  dat = bytearray(8)
  dat[1] = (0x40 if down else 0) | (0x10 if further else 0) | (0x20 if up else 0)
  m.frame(GEAR_STALK, bytes(dat))


def _mirror(speed=10.):
  m = Mk4StalkMirror()
  _speed(m, speed)
  _stalk(m)
  return m


class TestMk4StalkMirror(unittest.TestCase):
  """carstate's copy of the panda's stalk rules (gwm.h), frame by frame."""

  def test_gentle_release_while_moving_is_steering_only(self):
    m = _mirror()
    _stalk(m, down=True)
    self.assertEqual([], m.pop_events()[0])
    _stalk(m)
    self.assertEqual(["lat"], m.pop_events()[0])

  def test_detent_with_the_brake_up_is_acc(self):
    m = _mirror()
    _stalk(m, down=True, further=True)
    self.assertEqual(["acc"], m.pop_events()[0])
    _stalk(m)
    self.assertEqual([], m.pop_events()[0])  # the detent gesture's own release is nothing

  def test_sweep_through_gentle_to_the_detent_is_one_acc(self):
    m = _mirror()
    _stalk(m, down=True)
    _stalk(m, down=True, further=True)
    _stalk(m)
    self.assertEqual(["acc"], m.pop_events()[0])

  def test_detent_with_the_brake_down_is_steering_only(self):
    m = _mirror()
    _brake(m, True)
    _stalk(m, down=True, further=True)
    self.assertEqual(["lat"], m.pop_events()[0])

  def test_at_a_stop_no_gesture_at_all(self):
    # car_events lets steering engage with a foot on the brake only because no gesture fires below 0.5 m/s
    for speed in (0., 0.4):
      with self.subTest(speed=speed):
        m = _mirror(speed)
        _stalk(m, down=True, further=True)
        _stalk(m)
        _stalk(m, down=True)
        _stalk(m)
        self.assertEqual([], m.pop_events()[0])
    m = _mirror(0.6)
    _stalk(m, down=True, further=True)
    self.assertEqual(["acc"], m.pop_events()[0])

  def test_order_within_a_step_is_the_panda_order(self):
    # Council / Terra T6: the brake as of the detent frame decides, not the step's last brake value
    m = _mirror()
    _brake(m, True)
    _stalk(m, down=True, further=True)
    _brake(m, False)
    self.assertEqual(["lat"], m.pop_events()[0])
    m = _mirror()
    _brake(m, True)
    _brake(m, False)
    _stalk(m, down=True, further=True)
    self.assertEqual(["acc"], m.pop_events()[0])
    # Terra T1: the speed as of the gesture's start decides
    m = _mirror(0.3)
    _stalk(m, down=True, further=True)
    _speed(m, 10.)
    self.assertEqual([], m.pop_events()[0])

  def test_every_gesture_is_a_fresh_event(self):
    # Terra T8: two detents in a row are two presses, however the steps split them
    m = _mirror()
    _stalk(m, down=True, further=True)
    _stalk(m)
    _stalk(m, down=True, further=True)
    self.assertEqual(["acc", "acc"], m.pop_events()[0])

  def test_every_fresh_up_is_reported(self):
    m = _mirror()
    _stalk(m, up=True)
    self.assertTrue(m.pop_events()[1])
    _stalk(m, up=True)
    self.assertFalse(m.pop_events()[1])  # held: no new cancel
    _stalk(m)
    _stalk(m, up=True)
    self.assertTrue(m.pop_events()[1])

  def test_up_cancels_the_pending_gestures(self):
    # Terra T12: UP then a gentle DOWN then UP+DOWN: the masked DOWN must not read as a gentle release
    m = _mirror()
    _stalk(m, up=True)
    _stalk(m, down=True)
    _stalk(m, down=True, up=True)
    self.assertEqual([], m.pop_events()[0])
    m = _mirror()
    _stalk(m, down=True, further=True)
    _stalk(m, up=True)
    self.assertEqual([], m.pop_events()[0])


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
