import unittest

from opendbc.can.packer import CANPacker
from opendbc.car import gen_empty_fingerprint
from opendbc.car.gwm import gwmcan
from opendbc.car.gwm.fingerprints import FINGERPRINTS
from opendbc.car.gwm.interface import CarInterface, MK4_ONLY_MSGS
from opendbc.car.gwm.values import CAR


class TestGwmInterface(unittest.TestCase):
  def _dashcam_only(self, candidate, main_bus, docs=False, is_release=False):
    return CarInterface.get_params(candidate, gen_empty_fingerprint() | {0: main_bus}, [], True, is_release, docs).dashcamOnly

  def test_mk4_needs_its_own_messages(self):
    mk4 = FINGERPRINTS[CAR.GWM_HAVAL_H6_MK4][0]
    self.assertFalse(self._dashcam_only(CAR.GWM_HAVAL_H6_MK4, mk4))
    self.assertTrue(self._dashcam_only(CAR.GWM_HAVAL_H6_MK4, {}))
    for msg in MK4_ONLY_MSGS:
      self.assertTrue(self._dashcam_only(CAR.GWM_HAVAL_H6_MK4, {a: n for a, n in mk4.items() if a != msg}), hex(msg))

  def test_dashcam_in_release(self):
    # release pandas do not have the safety mode
    for candidate in CAR:
      self.assertTrue(self._dashcam_only(candidate, FINGERPRINTS[CAR.GWM_HAVAL_H6_MK4][0], is_release=True), candidate)

  def test_mk3_and_docs_do_not(self):
    self.assertFalse(self._dashcam_only(CAR.GWM_HAVAL_H6, {}))
    self.assertFalse(self._dashcam_only(CAR.GWM_HAVAL_H6_MK4, {}, docs=True))

  def test_mk3_inactive_long_idles_the_cameras_own_request(self):
    packer = CANPacker("gwm_haval_h6_mk3_generated")
    CAN = gwmcan.CanBus(None, fingerprint={0: {}, 1: {}, 2: {}})
    idle = {"SPEED_REAL": 30, "COUNTER_BRAKE": 3, "BYPASSME_1": 0x1FFFF, "BYPASSME_2": 5, "BYPASS_ACC1": 7, "BYPASS_ACC2": 9, "COUNTER_ACC": 4,
            "BRAKE_OR_GAS_REQ": gwmcan.REQ_IDLE, "STANDSTILL_1": 0, "STANDSTILL_2": 4, "STANDSTILL_3": 0}
    camera_on = {"BRAKE_OR_GAS_REQ": gwmcan.REQ_BRAKE, "STANDSTILL_1": 1, "STANDSTILL_2": 3, "STANDSTILL_3": 1}
    sent = [gwmcan.create_longitudinal_command(packer, CAN, values, -1., False, True) for values in (idle, idle | camera_on)]
    self.assertEqual(*sent)
    for request in (4, 20):  # not requests: passed on
      dat = gwmcan.create_longitudinal_command(packer, CAN, idle | {"BRAKE_OR_GAS_REQ": request}, 1., False, False)[1]
      self.assertEqual(request, dat[9] & 0x1F)


if __name__ == "__main__":
  unittest.main()
