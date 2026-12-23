"""MK4 cluster: the ICC icon and set speed (0x2AB) show while ACC is engaged, gas override included, and are hidden otherwise."""
import unittest
from types import SimpleNamespace

from opendbc.car.gwm import gwmcan
from opendbc.car.gwm.carcontroller import CarController
from opendbc.car.gwm.gwmcan import CanBus
from opendbc.car.gwm.interface import CarInterface
from opendbc.car.gwm.values import CAR, GwmSafetyFlags


# a real camera 0x2AB (nGoline's drive 000000cd): standby, the camera's default set speed of 30 km/h in byte 22
REAL_ACC = bytes.fromhex(
  "005c4c2800800000d780000000000007ed80128000211e07f400000000000007" +
  "765000214f2d8007fe24219450000007003c7879e0000000032819e236f38a94")


def _cc(enabled, long_active, set_speed_kph=None):
  hud = SimpleNamespace(speedVisible=set_speed_kph is not None, setSpeed=(set_speed_kph or 0) / 3.6)
  return SimpleNamespace(enabled=enabled, longActive=long_active, hudControl=hud)


def _raw(b17=0x02, b18=0x12, b21=0x22, b22=115):
  b = bytearray(64)
  b[17], b[18], b[21], b[22] = b17, b18, b21, b22
  return bytes(b)


class TestMk4AccCluster(unittest.TestCase):
  CAN = CanBus(None, fingerprint={0: {}, 1: {}, 2: {}})

  def setUp(self):
    self.cc = CarController.__new__(CarController)
    self.cc.is_mk4 = True
    self.cc.CP = CarInterface.get_non_essential_params(CAR.GWM_HAVAL_H6_MK4)
    self.cc.enabled_prev = False
    self.cc.long_active_prev = False
    self.cc.cancel_demote_frames = 0
    self.cc.lkas_standby_frames = 0
    self.cc.exit_chime_frames = 0
    self.cc.exit_flag_seen = False
    self.cc.acc_gas_override = False

  def _step(self, enabled, long_active, gas=False, n=1, set_speed_kph=None):
    for _ in range(n):
      CC = _cc(enabled, long_active, set_speed_kph)
      self.cc.update_quiet_cancel(CC, gas, False, False)
    return gwmcan.create_acc_cluster_mk4(self.CAN, _raw(), CC.longActive or self.cc.acc_gas_override, self.cc.cancel_demote_frames > 0,
                                         self.cc.exit_chime_frames > 0, self.cc.set_speed_kph(CC))[1]

  def test_engaged_passes_the_camera_frame_through(self):
    # 0x2AB carries a MAC (b56..63): with openpilot's set speed already in it, or none to show, the frame is the camera's own
    for kph in (None, 115, 255):
      self.assertEqual(self._step(True, True, n=5, set_speed_kph=kph), _raw())

  def test_engaged_shows_openpilot_set_speed(self):
    for gas in (False, True):  # gas override included
      out = self._step(True, not gas, gas=gas, set_speed_kph=60)
      self.assertEqual(out[22], 60)
      self.assertEqual([i for i in range(64) if out[i] != _raw()[i] and i != 16], [22])
      self.assertEqual(out[16], gwmcan.checksum(out[17:24], 0x40))

  def test_not_engaged_keeps_the_camera_set_speed(self):
    self.assertEqual(self._step(False, False, n=300, set_speed_kph=60)[22], 115)
    self.assertEqual(self._step(True, False, n=300, set_speed_kph=60)[22], 115)  # steering only

  def test_gas_override_passes_the_camera_frame_through(self):
    self._step(True, True, n=5)
    for _ in range(50):
      self.assertEqual(self._step(True, False, gas=True), _raw())
    self.assertTrue(self.cc.acc_gas_override)
    self.assertEqual(self._step(True, True), _raw())  # pedal released, ACC resumes

  def test_engage_with_gas_down_is_icc_on(self):
    # engaged at 83 km/h with the pedal down; longActive never rose so the icon was hidden
    self._step(False, False, n=300)
    out = self._step(True, False, gas=True, n=20)
    self.assertTrue(self.cc.acc_gas_override)
    self.assertEqual(out, _raw())

  def test_flex_steering_only_with_gas_down_is_icc_off(self):
    self.cc.CP.safetyConfigs[-1].safetyParam |= GwmSafetyFlags.FLEX_ENGAGE.value
    self._step(False, False, n=300)
    out = self._step(True, False, gas=True, n=20)
    self.assertFalse(self.cc.acc_gas_override)
    self.assertEqual(out[21] & 0x07, 0)

  def test_gas_from_lat_only_does_not_show_icc(self):
    self._step(True, False, n=300)
    out = self._step(True, False, gas=True, n=20)
    self.assertNotEqual(out[18] & 0x3F, 0x1A)
    self.assertEqual(out[21] & 0x07, 0)

  def test_disengage_while_on_gas_drops_the_icon(self):
    self._step(True, True, n=5)
    self._step(True, False, gas=True, n=10)
    self._step(False, False, gas=True)
    self.assertFalse(self.cc.acc_gas_override)

  def test_brake_after_gas_is_a_normal_cancel(self):
    self._step(True, True, n=5)
    self._step(True, False, gas=True, n=10)
    out = self._step(True, False)  # pedal up, MADS brake keeps longActive off
    self.assertFalse(self.cc.acc_gas_override)
    self.assertNotEqual(out[18] & 0x3F, 0x1A)

  def test_openpilot_off_hides_icc(self):
    out = self._step(False, False, n=300)
    self.assertEqual(out[21] & 0x07, 0)  # 0 = OEM "disabled": no ICC icon / stale Vmax
    self.assertEqual(out[18], 0x12)      # state untouched: no new cluster transition
    self.assertEqual(out[16], gwmcan.checksum(out[17:24], 0x40))

  def test_lat_only_hides_icc(self):
    out = self._step(True, False, n=300)
    self.assertEqual(out[21] & 0x07, 0)

  def test_cancel_is_a_single_cluster_change(self):
    # hiding only after the ~2 s grace showed the dashes again, a second change per cancel
    self._step(True, True, n=5)
    out = self._step(True, False)
    self.assertGreater(self.cc.cancel_demote_frames, 0)
    self.assertEqual((out[18], out[21] & 0x07), (0x12, 0))
    out = self._step(True, False, n=200)
    self.assertEqual(self.cc.cancel_demote_frames, 0)
    self.assertEqual((out[18], out[21] & 0x07), (0x12, 0))


class TestMk4AccClusterFrame(unittest.TestCase):
  CAN = CanBus(None, fingerprint={0: {}, 1: {}, 2: {}})

  def test_off_clears_only_the_dashes(self):
    out = gwmcan.create_acc_cluster_mk4(self.CAN, _raw(b21=0x23))[1]
    self.assertEqual(out[21], 0x20)
    self.assertEqual(out[18], 0x12)
    self.assertEqual(out[22], 115)
    self.assertEqual(out[16], gwmcan.checksum(out[17:24], 0x40))

  def test_set_speed_on_a_real_frame(self):
    out = gwmcan.create_acc_cluster_mk4(self.CAN, REAL_ACC, active=True, set_speed_kph=85)[1]
    self.assertEqual([i for i in range(64) if out[i] != REAL_ACC[i]], [16, 22])
    # the value the camera sent gives back its exact frame, CRC included: this pins the byte, its CRC block and the xor
    self.assertEqual(gwmcan.create_acc_cluster_mk4(self.CAN, out, active=True, set_speed_kph=30)[1], REAL_ACC)

  def test_active_is_the_camera_frame_whatever_the_masks(self):
    out = gwmcan.create_acc_cluster_mk4(self.CAN, _raw(b21=0x23), active=True, cancel_demote=True, hide_exit_chime=True)[1]
    self.assertEqual(out, _raw(b21=0x23))


if __name__ == "__main__":
  unittest.main()
