"""MK4 longitudinal through the real CarInterface and the panda, both on the same frames."""
import unittest

from typing import NamedTuple

from opendbc.can.packer import CANPacker
from opendbc.car import gen_empty_fingerprint, structs
from opendbc.car.gwm.gwmcan import MK4_GAS_COAST, checksum
from opendbc.car.gwm.interface import CarInterface
from opendbc.car.gwm.values import CAR, GwmSafetyFlags
from opendbc.safety.tests.libsafety import libsafety_py

LongCtrlState = structs.CarControl.Actuators.LongControlState
STALK_REST, STALK_GENTLE, STALK_DETENT, STALK_UP = 0x0F, 0x4B, 0x5A, 0x2D
REQ_IDLE, REQ_GAS, REQ_BRAKE = 8, 12, 13
ACC_FAULT, ACC_INACTIVE, ACC_AVAILABLE, ACC_ACTIVE, ACC_LETTING_GO = range(5)


class AccCmd(NamedTuple):
  request: int
  gas: int      # GAS_CMD, on a gas request above MK4_GAS_COAST
  brake: int    # counts below the released brake
  standstill: bool
  brake_state: bool
  speed_real: int


class LongSim:
  """10 ms steps, the camera's ACC_CMD on every second one. Every frame sent must be the camera's next one and pass the panda."""

  def __init__(self, flex=False, brake_ready=True):
    CP = CarInterface.get_params(CAR.GWM_HAVAL_H6_MK4, gen_empty_fingerprint(), [], True, False, False)
    if flex:
      CP.safetyConfigs[-1].safetyParam |= GwmSafetyFlags.FLEX_ENGAGE.value
    self.CI = CarInterface(CP)
    self.packer = CANPacker('gwm_haval_h6_mk4_generated')
    self.safety = libsafety_py.libsafety
    self.safety.set_safety_hooks(structs.CarParams.SafetyModel.gwm, CP.safetyConfigs[-1].safetyParam)
    self.safety.init_tests()
    self.frame = 0
    self.step(active=False, brake_ready=brake_ready)
    self.step(active=False, stalk=STALK_DETENT, brake_ready=brake_ready)
    assert self.safety.get_controls_allowed()

  def camera_frame(self, request, speed_real):
    dat = bytearray(64)
    dat[9], dat[13], dat[14], dat[27], dat[28] = request, 140, speed_real, 0, 0
    dat[56:] = self.frame.to_bytes(8, "big")  # freshness value and MAC
    return bytes(dat)

  def step(self, state=LongCtrlState.off, accel=0., active=True, kph=0., brake=False, gas=False, stalk=STALK_REST,
           camera_request=REQ_IDLE, camera_speed=50, camera_acc=ACC_ACTIVE, brake_ready=True, cancel=False):
    self.frame += 1
    wheels = {f"{w}_WHEEL_SPEED": kph for w in ("FRONT_LEFT", "FRONT_RIGHT", "REAR_LEFT", "REAR_RIGHT")}
    wheels["REAR_COUNTER"] = self.packer.counters.get(0x13B, 0)
    frames = [self.packer.make_can_msg(name, 0, values) for name, values in (
      ("WHEEL_SPEEDS", wheels), ("BRAKE2", {"PEDAL_BRAKE_PRESSED": int(brake)}), ("GAS_PEDAL", {"GAS_PEDAL_USER": 20 * gas}),
      ("GEAR_STALK", {"GEAR_STALK_POSITION": stalk}), ("DRIVE_GEAR", {"DRIVE_MODE_GEAR_REAL": 1}), ("BRAKE", {"ACC_BRAKE_READY": int(brake_ready)}),
      ("STEER_AND_AP_STALK", {"AP_CANCEL_COMMAND": int(cancel)}))]
    camera = [self.camera_frame(camera_request, camera_speed)] if self.frame % 2 == 0 else []
    frames += [(0x143, dat, 2) for dat in camera]
    if self.frame % 10 == 0:
      frames.append(self.packer.make_can_msg("ACC", 2, {"CRUISE_STATE_2": camera_acc}))
    for addr, dat, bus in frames:
      self.safety.safety_rx_hook(libsafety_py.make_CANPacket(addr, bus, bytes(dat)))
    self.CS = self.CI.update([(self.frame * 10_000_000, frames)])

    CC = structs.CarControl.new_message()
    CC.enabled = CC.longActive = active
    CC.actuators.longControlState = state
    CC.actuators.accel = accel
    sent = [dat for addr, dat, bus in self.CI.apply(CC.as_reader(), self.frame * 10_000_000)[1] if (addr, bus) == (0x143, 0)]
    assert [d[56:] for d in sent] == [d[56:] for d in camera]
    for dat in sent:
      assert (dat[8], dat[24]) == (checksum(dat[9:16], 0xEF), checksum(dat[25:32], 0x87))
      assert self.safety.safety_tx_hook(libsafety_py.make_CANPacket(0x143, 0, dat)), f"the panda blocked {self.decode(dat)}"
    cmds = [self.decode(dat) for dat in sent]
    assert all(cmd.brake > 0 for cmd in cmds if cmd.request == REQ_BRAKE)
    return cmds

  def run(self, steps, *args, **kwargs):
    return [cmd for _ in range(steps) for cmd in self.step(*args, **kwargs)]

  @staticmethod
  def decode(dat):
    assert (dat[12] >> 7) == (dat[29] >> 7)
    request, gas = dat[9] & 0x1F, (dat[27] & 0x1F) << 8 | dat[28]
    return AccCmd(request, gas - MK4_GAS_COAST if request == REQ_GAS else gas, 140 - dat[13], bool(dat[12] & 0x20), not dat[29] & 0x80, dat[14])


DRIVER = {"brake": {"brake": True}, "gas": {"gas": True}, "UP": {"stalk": STALK_UP}, "cancel": {"cancel": True}}


class TestMk4LongDriver(unittest.TestCase):
  def test_the_driver_ends_gas_and_brake_in_the_same_step(self):
    # longActive still on, as controlsd leaves it for a step or two
    for name, driver in DRIVER.items():
      for accel, request in ((1., REQ_GAS), (-1., REQ_BRAKE)):
        for camera_request in (REQ_IDLE, request):  # the camera's own ACC may be on
          with self.subTest(driver=name, accel=accel, camera_request=camera_request):
            sim = LongSim()
            self.assertEqual(request, sim.run(10, LongCtrlState.pid, accel, kph=36.)[-1].request)
            for cmd in sim.run(2, LongCtrlState.pid, accel, kph=36., camera_request=camera_request, **driver):
              self.assertEqual((REQ_IDLE, 0, 0), cmd[:3])

  def test_a_gentle_pull_ends_gas_and_brake_only_with_flex(self):
    # in the step the panda goes to steering only
    for flex in (False, True):
      for accel, request in ((1., REQ_GAS), (-1., REQ_BRAKE)):
        with self.subTest(flex=flex, accel=accel):
          sim = LongSim(flex)
          sim.run(10, LongCtrlState.pid, accel, kph=36.)
          sim.run(2, LongCtrlState.pid, accel, kph=36., stalk=STALK_GENTLE)
          for cmd in sim.run(4, LongCtrlState.pid, accel, kph=36.):
            self.assertEqual(REQ_IDLE if flex else request, cmd.request)
          sim.step(active=False, kph=36.)
          sim.step(active=False, kph=36., stalk=STALK_DETENT)
          self.assertEqual(request, sim.run(10, LongCtrlState.pid, accel, kph=36.)[-1].request)

  def test_a_gentle_pull_while_stopped_keeps_the_brake(self):
    sim = LongSim(flex=True)
    sim.run(10, LongCtrlState.stopping, -1.)
    held = [*sim.run(2, LongCtrlState.stopping, -1., stalk=STALK_GENTLE), *sim.run(10, LongCtrlState.stopping, -1.)]
    self.assertGreater(min(cmd.brake for cmd in held), 0)
    self.assertFalse(sim.CS.buttonEvents)
    # the brake pedal still ends it
    self.assertEqual({0}, {cmd.brake for cmd in sim.run(4, LongCtrlState.stopping, -1., brake=True)})

  def test_only_light_brakes_are_toned_down(self):
    # 66 counts at -3.5 m/s^2
    for accel, brake in ((-0.25, 4), (-0.36, 6), (-0.5, 8), (-1., 18), (-2., 37), (-3.5, 66)):
      with self.subTest(accel=accel):
        self.assertEqual((REQ_BRAKE, 0, brake), LongSim().run(10, LongCtrlState.pid, accel, kph=36.)[-1][:3])

  def test_no_brake_request_with_the_brake_released(self):
    # below MK4_BRAKE_HYST_MIN_SPEED the sign of the accel decides
    for accel in (-0.001, -0.02, -0.035, -0.06):
      with self.subTest(accel=accel):
        self.assertEqual((REQ_BRAKE, 0, 1), LongSim().run(10, LongCtrlState.pid, accel, kph=10.)[-1][:3])

  def test_openpilot_goes_on_when_the_camera_drops_its_acc(self):
    # and only the driver ends it
    for flex in (False, True):
      for camera_acc in (ACC_INACTIVE, ACC_AVAILABLE, ACC_LETTING_GO):
        for accel, request in ((1., REQ_GAS), (-1., REQ_BRAKE)):
          for name, driver in DRIVER.items():
            with self.subTest(flex=flex, camera_acc=camera_acc, accel=accel, driver=name):
              sim = LongSim(flex)
              before = sim.run(20, LongCtrlState.pid, accel, kph=36.)[-1]
              self.assertEqual(request, before.request)
              for _ in range(200):
                self.assertTrue(all(cmd == before for cmd in sim.step(LongCtrlState.pid, accel, kph=36., camera_acc=camera_acc)))
                self.assertTrue(sim.CS.cruiseState.available)
                self.assertFalse(sim.CS.accFaulted or sim.CS.carFaultedNonCritical)
              for cmd in sim.run(2, LongCtrlState.pid, accel, kph=36., camera_acc=camera_acc, **driver):
                self.assertEqual((REQ_IDLE, 0, 0), cmd[:3])
              self.assertEqual(name == "gas", sim.safety.get_controls_allowed())

  def test_a_camera_fault_ends_openpilot(self):
    sim = LongSim()
    sim.run(20, LongCtrlState.pid, 1., kph=36., camera_acc=ACC_FAULT)
    self.assertTrue(sim.CS.accFaulted)
    self.assertFalse(sim.CS.cruiseState.available)

  def test_the_brake_module_refusing_the_acc(self):
    for seen in (True, False):  # a car that never sends the signal has nothing to report
      with self.subTest(seen=seen):
        sim = LongSim(brake_ready=seen)
        sim.run(10, brake_ready=seen)
        for ready in (seen, False, False, seen):
          sim.step(LongCtrlState.pid, -1., kph=36., brake_ready=ready)
          self.assertEqual(seen and not ready, sim.CS.carFaultedNonCritical)
          self.assertFalse(sim.CS.accFaulted)


if __name__ == "__main__":
  unittest.main()
