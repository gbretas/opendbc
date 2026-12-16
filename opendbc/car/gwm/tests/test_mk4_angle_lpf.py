"""MK4 requested-angle low-pass: the model's curvature alternates frame to frame (route 1ec: +-3 deg of wheel at
5 kph while stopping behind a car, ~1 deg at highway); the wheel followed it. The filter must damp that jitter and
still follow a real steering change quickly at highway speed."""
import unittest
from types import SimpleNamespace

from opendbc.car.gwm.carcontroller import CarController, MK4_ANGLE_LPF_DT, mk4_angle_lpf
from opendbc.car.gwm.interface import CarInterface
from opendbc.car.gwm.values import CAR
from opendbc.car.vehicle_model import VehicleModel


def _run(targets, v_kph, start=0.0):
  y, out = start, []
  for x in targets:
    y = mk4_angle_lpf(y, x, v_kph)
    out.append(y)
  return out


class TestMk4AngleLpf(unittest.TestCase):
  def test_low_speed_jitter_is_damped(self):
    targets = [5 + (3 if k % 2 else -3) for k in range(200)]  # +-3 deg every 20 ms around 5 deg
    out = _run(targets, 5, start=5.0)[50:]
    self.assertLess(max(out) - min(out), 0.6)  # was 6 deg peak to peak
    self.assertAlmostEqual(sum(out) / len(out), 5.0, delta=0.2)

  def test_highway_step_is_followed_quickly(self):
    out = _run([2.0] * 50, 100)
    k90 = next(k for k, y in enumerate(out) if y >= 1.8)
    self.assertLessEqual(k90 * MK4_ANGLE_LPF_DT, 0.16)  # 90% within ~0.15 s (tau 0.06 s)

  def test_no_steady_state_error(self):
    for v in (0, 30, 60, 120):
      self.assertAlmostEqual(_run([7.5] * 500, v)[-1], 7.5, places=3)


class TestMk4AngleCommandAntiWindup(unittest.TestCase):
  """Terra X1: the EPS clamp held the command at the wheel while the filter kept integrating a 20 deg target; after
  the target reversed and the EPS obeyed again, the command went 1 -> 4 deg the old way."""
  def setUp(self):
    CP = CarInterface.get_non_essential_params(CAR.GWM_HAVAL_H6_MK4)
    self.cc = CarController.__new__(CarController)
    self.cc.CP, self.cc.VM, self.cc.is_mk4 = CP, VehicleModel(CP), True
    self.cc.apply_angle_last, self.cc.angle_lpf = 0.0, 0.0

  def _step(self, target, wheel, obeying, kph=5.0):
    CS = SimpleNamespace(out=SimpleNamespace(vEgoRaw=kph / 3.6, steeringAngleDeg=wheel),
                         eps_stock_values={"A_RX_STEER_REQUESTED": 1 if obeying else 2})
    a = self.cc.angle_command(target, CS, True)
    self.cc.apply_angle_last = a
    return a

  def test_no_old_direction_push_after_eps_reacquires(self):
    self._step(0.0, 0.0, True)
    for _ in range(50):  # 1 s: target 20 deg, EPS not obeying, wheel stays at 0
      self._step(20.0, 0.0, False)
    out = [self._step(0.0, 0.0, True) for _ in range(50)]  # target back to 0, EPS obeys again
    self.assertLessEqual(max(out), 1.0 + 1e-6)
    self.assertLess(out[-1], 0.2)

  def test_band_change_moves_no_more_than_a_rate_step(self):
    # 100 kph, command 3.5 deg ahead of the wheel (inside the 4 deg band); the EPS flips A_RX to 2 and the band drops
    # to 1 deg. Clamped after the rate limits, the command jumped 2.5 deg in one frame and the panda blocked it.
    for _ in range(100):
      self._step(3.5, 0.0, True, kph=100)
    out = [self.cc.apply_angle_last] + [self._step(3.5, 0.0, False, kph=100) for _ in range(100)]
    self.assertLess(max(abs(b - a) for a, b in zip(out, out[1:], strict=False)), 0.5)
    self.assertLessEqual(out[-1], 1.0 + 1e-6)


if __name__ == "__main__":
  unittest.main()
