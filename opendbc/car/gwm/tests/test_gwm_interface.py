import unittest

from opendbc.car import gen_empty_fingerprint
from opendbc.car.gwm.fingerprints import FINGERPRINTS
from opendbc.car.gwm.interface import CarInterface, MK4_ONLY_MSGS
from opendbc.car.gwm.values import CAR


class TestGwmInterface(unittest.TestCase):
  def _dashcam_only(self, candidate, main_bus, docs=False):
    return CarInterface.get_params(candidate, gen_empty_fingerprint() | {0: main_bus}, [], True, False, docs).dashcamOnly

  def test_mk4_needs_its_own_messages(self):
    mk4 = FINGERPRINTS[CAR.GWM_HAVAL_H6_MK4][0]
    self.assertFalse(self._dashcam_only(CAR.GWM_HAVAL_H6_MK4, mk4))
    self.assertTrue(self._dashcam_only(CAR.GWM_HAVAL_H6_MK4, {}))
    for msg in MK4_ONLY_MSGS:
      self.assertTrue(self._dashcam_only(CAR.GWM_HAVAL_H6_MK4, {a: n for a, n in mk4.items() if a != msg}), hex(msg))

  def test_mk3_and_docs_do_not(self):
    self.assertFalse(self._dashcam_only(CAR.GWM_HAVAL_H6, {}))
    self.assertFalse(self._dashcam_only(CAR.GWM_HAVAL_H6_MK4, {}, docs=True))


if __name__ == "__main__":
  unittest.main()
