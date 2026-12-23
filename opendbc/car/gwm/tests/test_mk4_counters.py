import unittest

from opendbc.car.gwm import gwmcan
from opendbc.car.gwm.gwmcan import CanBus

CAN = CanBus(None, fingerprint={0: {}, 1: {}, 2: {}})


class TestMk4Counters(unittest.TestCase):
  def test_counter_wraps_at_15(self):
    # stock GWM counters run 0-14 and never send 15
    self.assertEqual([gwmcan.next_counter(c) for c in (0, 13, 14)], [1, 14, 0])

  def test_steer_command_never_sends_15(self):
    for cam in range(15):
      stock = bytearray(64)
      stock[15] = stock[23] = cam
      dat = gwmcan.create_steer_command_angle(CAN, bytes(stock), 0.0, True)[1]
      self.assertEqual(dat[15] & 0x0F, (cam + 1) % 15)  # COUNTER_1
      self.assertEqual(dat[23] & 0x0F, (cam + 1) % 15)  # COUNTER_2

  def test_commands_keep_every_other_bit_of_the_camera(self):
    # the DBC does not model all of these frames and the parser rounds the wide signals: only our bits may change
    ones = bytes([0xFF] * 64)
    zeros = bytes(64)
    for active in (True, False):
      steer = [gwmcan.create_steer_command_angle(CAN, stock, 12.3, active)[1] for stock in (zeros, ones)]
      acc = [gwmcan.create_longitudinal_command_mk4(CAN, stock, 0.5, active, False, False, False)[1] for stock in (zeros, ones)]
      acc_ours = {8, 13, 24, 28} | ({10, 11, 29, 30} if active else set())
      for (a, b), ours in ((steer, {8, 16, 17, 21, 22}), (acc, acc_ours)):
        for i in set(range(64)) - ours:
          self.assertNotEqual(a[i], b[i], i)
      self.assertEqual([(steer[k][56:], acc[k][56:]) for k in (0, 1)], [(zeros[56:], zeros[56:]), (ones[56:], ones[56:])])
      self.assertEqual([steer[k][15] & 0xF0 for k in (0, 1)], [0, 0xD0])  # never the MK3's torque request
      self.assertEqual({steer[k][17] << 6 | steer[k][18] >> 2 for k in (0, 1)}, {7796 + 123})

  def test_inactive_long_is_the_idle_camera_frame(self):
    # with its ACC off the camera sends gas 0 and BRAKE_CMD -41: nothing to change, so the frame goes byte for byte
    stock = bytearray(range(64))
    stock[9], stock[13], stock[27], stock[28] = 8, 140, 0, 0
    stock[8], stock[24] = gwmcan.checksum(stock[9:16], 0xEF), gwmcan.checksum(stock[25:32], 0x87)
    self.assertEqual(gwmcan.create_longitudinal_command_mk4(CAN, bytes(stock), 0.5, False, False, False, False)[1], bytes(stock))

  def test_inactive_long_idles_the_cameras_own_request(self):
    # b9 REQ, b10-12 and b29-31 the states, b12 bit 5 STANDSTILL, b13 brake, b27-28 gas, as the camera sends them
    def frame(request, state2, brake, gas, state):
      dat = bytearray(64)
      dat[9:14], dat[27:31] = [request, *state2, brake], [gas >> 8, gas & 0xFF, *state]
      dat[8], dat[24] = gwmcan.checksum(dat[9:16], 0xEF), gwmcan.checksum(dat[25:32], 0x87)
      return bytes(dat)

    idle = frame(8, (0x7F, 0xFF, 0x00), 140, 0, (0, 0))
    for request, *values in ((12, (0x7F, 0xFF, 0x80), 140, 300, (0x80, 0)), (13, (0x7F, 0xFF, 0x00), 110, 0, (0, 0)),
                             (25, (0x7F, 0xFF, 0x20), 100, 0, (0, 0))):
      self.assertEqual(gwmcan.create_longitudinal_command_mk4(CAN, frame(request, *values), 0., False, False, False, False)[1], idle, request)
    for request in (4, 8, 20):
      same = frame(request, (0x7F, 0xFF, 0x00), 140, 0, (0, 0))
      self.assertEqual(gwmcan.create_longitudinal_command_mk4(CAN, same, 0., False, False, False, False)[1], same)


if __name__ == "__main__":
  unittest.main()
