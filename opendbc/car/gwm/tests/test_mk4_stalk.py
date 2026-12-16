import unittest

from opendbc.car.gwm.gwmcan import gwm_checksum
from opendbc.car.gwm.mk4_stalk import AP_STALK, BRAKE2, GEAR_STALK, WHEEL_SPEEDS, Mk4StalkMirror, mk4_stalk_cancel


def _speed(m, ms, crc_ok=True):
  raw = int(ms * 3.6 / 0.05924739 + 0.5)
  dat = bytearray(64)
  for i in (1, 3, 41, 43):
    dat[i], dat[i + 1] = raw >> 8, raw & 0xFF
  dat[0] = gwm_checksum(WHEEL_SPEEDS, None, dat) ^ (0 if crc_ok else 1)
  m.frame(WHEEL_SPEEDS, bytes(dat))


def _ap_cancel(m, crc_ok=True):
  dat = bytearray(8)
  dat[5] = 0x40  # AP_CANCEL_COMMAND, bit 46
  dat[0] = gwm_checksum(AP_STALK, None, dat) ^ (0 if crc_ok else 1)
  m.frame(AP_STALK, bytes(dat))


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
  m.in_drive = True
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

  def test_a_gesture_started_out_of_d_counts_for_nothing(self):
    # Terra T13 / Astra: DOWN is also the N->D shift; carstate's gear gate is latched at the DOWN edge
    for further in (False, True):
      with self.subTest(further=further):
        m = _mirror()
        m.in_drive = False
        _stalk(m, down=True)
        m.in_drive = True
        _stalk(m, down=True, further=further)
        _stalk(m)
        self.assertEqual([], m.pop_events()[0])

  def test_ap_cancel_ends_the_gesture(self):
    # Astra / Neon: a 0xA1 cancel drops the panda's controls; a detent or release of the same pull must not engage
    for further in (False, True):
      with self.subTest(further=further):
        m = _mirror()
        _stalk(m, down=True)
        _ap_cancel(m)
        _stalk(m, down=True, further=further)
        _stalk(m)
        self.assertEqual([], m.pop_events()[0])
    m = _mirror()
    _stalk(m, down=True, further=True)
    _ap_cancel(m)
    self.assertEqual([], m.pop_events()[0])

  def test_frames_the_panda_rejects_are_ignored(self):
    # Astra / Terra T14-T15 / Neon / Fable: a wrong length (no IndexError in CarInterface.update), a bad CRC
    m = _mirror(0.)
    _speed(m, 10., crc_ok=False)
    _stalk(m, down=True, further=True)
    self.assertEqual([], m.pop_events()[0])  # the panda still has 0 m/s: no gesture
    m = _mirror()
    _stalk(m, down=True)
    _ap_cancel(m, crc_ok=False)
    _stalk(m)
    self.assertEqual(["lat"], m.pop_events()[0])
    m = _mirror(0.)
    for address in (WHEEL_SPEEDS, BRAKE2, GEAR_STALK, AP_STALK):
      m.frame(address, b"\xff" * 4)
    self.assertEqual((0, False, False), (m.speed_mm_s, m.brake, m.down_prev))

  def test_wheel_speeds_decode_all_four_wheels(self):
    # Fable: each wheel's 13 bits at bytes 1, 3, 41, 43, averaged like the panda's sample
    m = Mk4StalkMirror()
    dat = bytearray(64)
    for i, raw in zip((1, 3, 41, 43), (0x1000, 0x0800, 0x0400, 0x0200), strict=True):
      dat[i], dat[i + 1] = (raw >> 8) | 0xE0, raw & 0xFF  # the top 3 bits are not speed
    dat[0] = gwm_checksum(WHEEL_SPEEDS, None, dat)
    m.frame(WHEEL_SPEEDS, bytes(dat))
    self.assertEqual(int(0x1E00 / 4 * 0.05924739 / 3.6 * 1000 + 0.5), m.speed_mm_s)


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
