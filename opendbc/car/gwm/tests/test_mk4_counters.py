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
      self.assertEqual({steer[k][17] << 6 | steer[k][18] >> 2 for k in (0, 1)}, {7796 + 123})

  def test_inactive_long_is_the_idle_camera_frame(self):
    # with its ACC off the camera sends gas 0 and BRAKE_CMD -41: nothing to change, so the frame goes byte for byte
    stock = bytearray(range(64))
    stock[9], stock[13], stock[27], stock[28] = 8, 140, 0, 192
    stock[8], stock[24] = gwmcan.checksum(stock[9:16], 0xEF), gwmcan.checksum(stock[25:32], 0x87)
    self.assertEqual(gwmcan.create_longitudinal_command_mk4(CAN, bytes(stock), 0.5, False, False, False, False)[1], bytes(stock))


if __name__ == "__main__":
  unittest.main()
