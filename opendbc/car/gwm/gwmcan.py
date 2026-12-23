import numpy as np
from opendbc.car import CanBusBase


class CanBus(CanBusBase):
  def __init__(self, CP=None, fingerprint=None) -> None:
    super().__init__(CP, fingerprint)

  @property
  def main(self) -> int:
    return self.offset

  @property
  def camera(self) -> int:
    return self.offset + 2


# ACC_CMD (0x143), as in gwm.h
REQ_GAS = 12
REQ_BRAKE = 13
REQ_HOLD = 25  # MK4: the brake at a standstill
REQ_IDLE = 8
REQ_ACTIVE = (REQ_GAS, REQ_BRAKE, REQ_HOLD)
GAS_MAX = 4577
MK4_GAS_COAST = 192  # GAS_CMD at 0 m/s^2, as on the MK3; without gas the MK4 camera sends 0
BRAKE_MAX = 107
BRAKE_RELEASED = 41  # brake counts (-BRAKE_CMD) where braking starts; the MK4 camera sends -41 whenever it does not brake


def next_counter(counter) -> int:
  """GWM counters run 0-14 (the stock ECUs never send 15; upstream commaai/opendbc#3841 found the same on MK3).
  Routes 1b5/1bc: our MK4 STEER_CMD sent 15 on ~6.5% of frames with % 16."""
  return (int(counter) + 1) % 15


# EPS_LKAS_ANGLE_CFG (byte 22) is a 0-100 ramp, 0x81 = 0 .. 0xE5 = 100, not a constant paired with 0x3F: the OEM camera
# starts its LKA with 0x3F/0x81 and raises it +4 per 20 ms frame (0.5 s), and lowers it -6 per frame on exit (routes 1d4
# 12:18, 1c8 33:34). We used to step 0x81 -> 0xE5. Whether the EPS scales its holding torque with it is unknown (the
# camera never holds an intermediate value); copying the OEM entry ramp is within what the EPS already accepts, and every
# hand-back then measures the EPS stiffness across the ramp (docs/mk4_lat_latch.md, "Authority byte"). Panda: unchecked.
MK4_STEER_CFG_ZERO = 0x81
MK4_STEER_CFG_FULL = 0xE5
MK4_STEER_CFG_RAMP_STEP = 4   # per 20 ms STEER_CMD frame, as the OEM camera
MK4_STEER_ANGLE_OFFSET = -779.6  # deg, STEER_REQUEST zero (gwm.h: raw 7796)


def create_steer_command_angle(CAN: CanBus, steer_stock_raw: bytes, apply_angle: float, lat_active: bool,
                               angle_cfg: int = MK4_STEER_CFG_FULL):
  """MK4: the camera's STEER_CMD (0x12B) with our angle, one counter step on. Everything else stays the camera's, its
  freshness value and MAC (bytes 56-63) included; the DBC cannot carry it (BYPASSME_5 is 259 bits, the parser's
  float64 keeps 53).

    bytes 17-18  STEER_REQUEST, 14 bits, 0.1 deg, offset -779.6
    byte 21      EPS_LKAS_ANGLE_ENABLE: 0x3F the EPS executes the angle, 0x1F idle
    byte 22      EPS_LKAS_ANGLE_CFG: authority (MK4_STEER_CFG_*)
    bytes 15, 23 low nibble: the same counter
    bytes 8, 16  CRC of the 7 bytes that follow

  Not steering: always the idle pair, never the camera's. The camera asserts 0x3F on its own (OEM lane keep) while
  openpilot is off, and with our angle that would tell the EPS to hold the wheel where it is."""
  angle_raw = int(np.clip(round((apply_angle - MK4_STEER_ANGLE_OFFSET) * 10), 0, 0x3FFF))
  b = bytearray(steer_stock_raw)
  b[17] = angle_raw >> 6
  b[18] = ((angle_raw & 0x3F) << 2) | (b[18] & 0x03)
  b[21] = 0x3F if lat_active else 0x1F
  b[22] = angle_cfg if lat_active else MK4_STEER_CFG_ZERO
  counter = next_counter(b[15] & 0x0F)
  b[15] = (b[15] & 0xF0) | counter
  b[23] = (b[23] & 0xF0) | counter
  b[8] = checksum(b[9:16], 0x9B)
  b[16] = checksum(b[17:24], 0x34)
  return 0x12B, bytes(b), CAN.main


def create_steer_command(packer, CAN: CanBus, camera_stock_values, steer: float, steer_req: bool):
  steer = int(steer)
  values = {
    "STEER_REQUEST": 1 if steer_req else 0,
    "SET_ME_X01": 1,
    "TORQUE_CMD": steer,
    "TORQUE_REFLECTED": -steer,
    "INVERT_DIRECTION": 1 if (steer > 0 and steer_req) else 0,
    "COUNTER": next_counter(camera_stock_values["COUNTER"]),
    "BYPASS_ME": camera_stock_values["BYPASS_ME"],
  }

  # calculate and insert basic checksum
  dat = packer.make_can_msg("STEER_CMD", 0, values)[1]
  values["BASIC_CHECKSUM"] = gwm_basic_chksum_for_0x12B(dat)
  # calculate and insert CRC
  dat = packer.make_can_msg("STEER_CMD", 0, values)[1]
  values["CRC_X9B"] = checksum(dat[9:16], 0x9B)

  return packer.make_can_msg("STEER_CMD", CAN.main, values)


def create_longitudinal_command(packer, CAN, longitudinal_stock_values, accel, active, standstill):
  """MK3. `accel` is the share of ACCEL_MAX (gas) or, negative, of ACCEL_MIN (brake)."""
  values = {s: longitudinal_stock_values[s] for s in ("SPEED_REAL", "COUNTER_BRAKE", "BYPASSME_1", "BYPASSME_2", "BYPASS_ACC1",
                                                      "BYPASS_ACC2", "COUNTER_ACC", "BRAKE_OR_GAS_REQ",
                                                      "STANDSTILL_1", "STANDSTILL_2", "STANDSTILL_3")}
  values |= {"BRAKE_CMD": 0, "GAS_CMD": 0}
  if not active and values["BRAKE_OR_GAS_REQ"] in REQ_ACTIVE:
    # the camera's own request goes no further: its idle frame
    values |= {"BRAKE_OR_GAS_REQ": REQ_IDLE, "STANDSTILL_1": 0, "STANDSTILL_2": 4, "STANDSTILL_3": 0}
  if active and accel < 0:
    values |= {
      "BRAKE_OR_GAS_REQ": REQ_BRAKE,
      "BRAKE_CMD": -BRAKE_RELEASED + accel * (BRAKE_MAX - BRAKE_RELEASED),
      "STANDSTILL_1": 1 if standstill else 0,
      "STANDSTILL_2": 3 if standstill else 4,
      "STANDSTILL_3": 0 if standstill else 1,
    }
  elif active:
    values |= {
      "BRAKE_OR_GAS_REQ": REQ_GAS,
      "GAS_CMD": np.interp(accel, [0.25, 1], [0, GAS_MAX]),
      "STANDSTILL_1": 0,
      "STANDSTILL_2": 4,
      "STANDSTILL_3": 1,
    }

  data = packer.make_can_msg("ACC_CMD", 0, values)[1]
  values["CRC_BRAKE_0xEF"] = checksum(data[9:16], 0xEF)
  values["CRC_ACC_0x87"] = checksum(data[25:32], 0x87)
  return packer.make_can_msg("ACC_CMD", CAN.main, values)


def create_longitudinal_command_mk4(CAN: CanBus, acc_cmd_stock_raw: bytes, accel: float, active: bool, standstill: bool,
                                    regen: bool, braking: bool, speed_real: int = 0, hold: bool = False):
  """MK4: the camera's ACC_CMD (0x143) with our gas or brake. Everything else stays the camera's, its counters and MAC
  (bytes 56-63) included.

    byte 9 low 5 bits           BRAKE_OR_GAS_REQ
    bytes 10-12 (18 bits)       BRAKE_GAS_STATE_2
    byte 12 bit 5               STANDSTILL
    byte 13                     BRAKE_CMD, offset -181
    byte 14                     SPEED_REAL, `speed_real` where the camera sends 0
    bytes 27-28 low 13 bits     GAS_CMD, 0 unless a gas request
    bytes 29-31 (20 bits)       BRAKE_GAS_STATE
    bytes 8, 24                 CRC of the 7 bytes that follow

  The powertrain takes brake or gas from the two STATE fields, not from the request: with a brake request over a copied
  gas state the e-motor stays in drive and never regenerates. `regen` is that state (carcontroller's MK4_REGEN_*).

  When its own ACC gives up during a stop the camera zeroes SPEED_REAL, and on that the car sets the parking brake."""
  b = bytearray(acc_cmd_stock_raw)
  brake_cmd, gas_cmd = -BRAKE_RELEASED, 0  # released, in gas mode and inactive too, as the camera: 0 braked under the gas
  if active:
    if braking:
      brake_cmd += round(accel * (BRAKE_MAX - BRAKE_RELEASED))
    else:
      gas_cmd = MK4_GAS_COAST + round(np.interp(accel, [0., 1.], [0, GAS_MAX]))
    b[9] = (b[9] & 0xE0) | (REQ_GAS if not braking else REQ_HOLD if hold else REQ_BRAKE)
    b[10:12] = b"\x7F\xFF"
    b[12] = (0x00 if regen else 0x80) | (0x20 if braking and standstill else 0x00) | (b[12] & 0x1F)
    b[14] = b[14] or speed_real
    b[29:31] = b"\x00\x00" if regen else b"\x80\x00"
    b[31] &= 0x0F
  elif b[9] & 0x1F in REQ_ACTIVE:
    # the camera's own request goes no further: its idle frame
    b[9] = (b[9] & 0xE0) | REQ_IDLE
    b[10:12] = b"\x7F\xFF"
    b[12] &= 0x1F
    b[29:31] = b"\x00\x00"
    b[31] &= 0x0F
  b[13] = brake_cmd + 181
  b[27] = (b[27] & 0xE0) | (gas_cmd >> 8)
  b[28] = gas_cmd & 0xFF
  b[8] = checksum(b[9:16], 0xEF)
  b[24] = checksum(b[25:32], 0x87)
  return 0x143, bytes(b), CAN.main


def create_wheel_touch(packer, CAN: CanBus, eps_stock_values, ea_simulated_torque: float):
  values = {s: eps_stock_values[s] for s in [
    "A_CRC_X61",
    "A_BYPASSME_2",
    "A_RX_STEER_REQUESTED",
    "A_BYPASSME_1",
    "A_COUNTER",
    "B_CRC_X61",
    "B_RX_DRIVER_TORQUE",
    "B_BYPASSME_1",
    "B_BYPASSME_2",
    "B_RX_EPS_TORQUE",
    "COUNTER",
    "B_BYPASSME_3",
  ]}

  values.update({
    "B_RX_DRIVER_TORQUE": ea_simulated_torque,
  })

  # B_CRC_X61: the packer's GWM checksum state fills it (opendbc/can/dbc.py)
  return packer.make_can_msg("RX_STEER_RELATED", CAN.camera, values)


def create_wheel_touch_mk4(CAN: CanBus, eps_stock_raw: bytes, spoof_torque: int):
  """MK4 hands-on keepalive. Re-transmit the EPS RX_STEER_RELATED (0x147) frame to the CAMERA bus with a
  spoofed driver torque, so the stock ADAS never enters its hands-off "hold the wheel" warning + safe-stop
  escalation (msg 683 byte5) and never limps the EPS mid-drive. comma's driver-monitoring camera is the real
  attention monitor (standard openpilot practice). The MK3 torque path does the equivalent via
  create_wheel_touch; MK4 uses the angle path and the MK4 DBC models only part of the 64-byte 0x147 frame, so
  we patch the RAW bytes and leave the unmodeled sub-blocks intact:
    B_RX_DRIVER_TORQUE = ((byte9 & 0x7F) << 4) | (byte10 >> 4), 11-bit signed  (verified vs CANParser)
    B_CRC_X61 (byte8)  = crc over bytes[9:16]  (same as create_wheel_touch)
  Only bytes 8/9/10 change. Sent to the camera bus only -- openpilot still reads the REAL driver torque from the
  main bus (0x147 there is untouched), so its override / steeringPressed logic is unaffected."""
  b = bytearray(eps_stock_raw)
  r = int(spoof_torque) & 0x7FF                       # 11-bit two's complement
  b[9] = (b[9] & 0x80) | ((r >> 4) & 0x7F)            # preserve bit79 (B_BYPASSME_1)
  b[10] = (b[10] & 0x0F) | ((r & 0x0F) << 4)          # preserve low nibble
  b[8] = checksum(bytes(b[9:16]), 0x61)               # recompute B-half CRC over the patched bytes
  return 0x147, bytes(b), CAN.camera


def create_buttons_command(packer, CAN: CanBus, counter, stock_msg, cancel_command=False):
  # AP_DECREASE_SPEED_COMMAND / AP_INCREASE_SPEED_COMMAND only exist on the MK3
  # STEER_AND_AP_STALK DBC, not MK4. Reading them unconditionally raised KeyError on MK4
  # and CRASHED the card daemon the first time openpilot sent a cancel (red screen, could
  # not re-engage). Guard with `if s in stock_msg` so MK4 skips the missing signals while
  # MK3 (which has all of them) is unchanged.
  values = {s: stock_msg[s] for s in [
    "STEERING_ANGLE",
    "STEERING_DIRECTION",
    "STEERING_RATE",
    "RATE_DIRECTION",
    "AP_ENABLE_COMMAND",
    "AP_DECREASE_SPEED_COMMAND",
    "AP_INCREASE_SPEED_COMMAND",
    "AP_REDUCE_DISTANCE_COMMAND",
    "AP_INCREASE_DISTANCE_COMMAND",
  ] if s in stock_msg}

  values |= {
    "AP_CANCEL_COMMAND":  stock_msg["AP_CANCEL_COMMAND"] or cancel_command,
    "COUNTER": counter,
  }

  # CRC_X2D: the packer's GWM checksum state fills it (opendbc/can/dbc.py)
  return packer.make_can_msg('STEER_AND_AP_STALK', CAN.camera, values)


def create_hud_command(packer, CAN: CanBus, hud_stock_values, steer_required: bool):
  """MK3"""
  values = {s: hud_stock_values[s] for s in [
    "BYPASSME_1",
    "BYPASSME_2",
    "BY_PASSME",
    "COUNTER",
    "BYPASSME_3",
    "BYPASSME_4",
    "BYPASSME_5",
    "BYPASSME_6",
    "CRUISE_STATE",
    "LKAS_STATE",
  ]}
  if steer_required:
    values["LKAS_STATE"] = 5

  data = packer.make_can_msg("LATERAL_STATE", 0, values)[1]
  values["CRC_X66"] = checksum(data[17:24], 0x66)

  return packer.make_can_msg("LATERAL_STATE", CAN.main, values)


def create_hud_command_mk4(CAN: CanBus, hud_stock_raw: bytes, steer_required: bool, lkas_standby: bool = False,
                           hide_hands_off: bool = False):
  """MK4: the camera's LATERAL_STATE (0x23D) with our LKAS_STATE.

    byte 17 bits 3-5  LKAS_STATE
    byte 19 bits 4-5  HANDS_OFF_WARNING: 3 while the cluster shows "Perdendo o controle. Assuma a direção" and chimes
    byte 16           CRC of bytes 17-23"""
  b = bytearray(hud_stock_raw)
  if steer_required:
    b[17] = (b[17] & ~0x38) | 0x28  # 5
  elif lkas_standby and (b[17] & 0x38) == 0:
    # After a full disengage show LKAS_STATE 1 instead of the camera's idle 0: 5 -> 0 sets off the
    # cluster take-over alarm (route 1b5). Camera-owned states (drift-out warnings) still pass through.
    b[17] |= 0x08
  if hide_hands_off:
    b[19] &= ~0x30
  b[16] = checksum(b[17:24], 0x66)
  return 0x23D, bytes(b), CAN.main


def create_speed_up_click_mk4(CAN: CanBus):
  """One wheel-scroll UP click (WHEEL_ACC_BUTTONS 0x254, AP_INCREASE_SPEED_COMMAND) to the camera. A real click is a
  single 0x254 frame with byte2 0x10 among all-zero ones (route 1e8); no counter or checksum. Panda allows only
  this payload, only to the camera and only while controls are allowed."""
  return 0x254, bytes([0, 0, 0x10, 0, 0, 0, 0, 0]), CAN.camera


def create_acc_cluster_mk4(CAN: CanBus, acc_stock_raw: bytes, active: bool = False, cancel_demote: bool = False,
                          hide_exit_chime: bool = False, set_speed_kph: int | None = None):
  """MK4: the camera's ACC (0x2AB) for the cluster; the panda blocks the camera's own frame.

  ACC engaged (gas override included): the camera's frame with openpilot's set speed in byte 22, the one the cluster draws.
  With no set speed, or the same one, the frame goes byte for byte, the MAC in bytes 56-63 still valid.

  Otherwise (openpilot off or steering only), masked:
    byte 21 low 3 bits (follow dashes) 0: no ICC icon. The camera keeps reporting "available" with a frozen set speed.
    cancel_demote: byte 18 state 1 -> 2, see CarController.update_quiet_cancel
    hide_exit_chime: byte 17 bit 2 cleared, see CarController.update_quiet_cancel

  Byte 16 is the CRC of bytes 17-23."""
  b = bytearray(acc_stock_raw)
  if active:
    if set_speed_kph is not None:
      b[22] = set_speed_kph
  else:
    if cancel_demote:
      b[18] = (b[18] & ~0x3F) | 0x12
    b[21] &= ~0x07
    if hide_exit_chime:
      b[17] &= ~0x04
  if b != acc_stock_raw:
    b[16] = checksum(b[17:24], 0x40)
  return 0x2AB, bytes(b), CAN.main


def checksum(data, xor_output):
  crc = 0
  for byte in data:
    crc ^= byte
    for _ in range(8):
      crc = ((crc << 1) ^ 0x1D) if (crc & 0x80) else (crc << 1)
      crc &= 0xFF
  return crc ^ xor_output


def gwm_basic_chksum_for_0x12B(d: bytearray) -> int:
  invert_direction = d[12] >> 7 & 0x1
  counter = d[15] & 0xF
  steer_requested = d[15] >> 5 & 0x1
  return (28 - (steer_requested * 8) - counter - invert_direction) & 0x1F


# The RX-checked messages' CRCs as the panda checks them (safety/modes/gwm.h gwm_compute_checksum):
# (address, CRC byte) -> xor_out; each CRC covers the 7 bytes after it.
GWM_RX_CRC = {(0xA1, 0): 0x2D, (0x13B, 0): 0x7F, (0x13B, 40): 0x1A, (0x147, 8): 0x61, (0x60, 8): 0x95, (0x120, 0): 0xEE,
              (0xC7, 0): 0x22, (0xB5, 24): 0xFB}
# those whose counter the panda checks on the MK4; on the MK3 it checks them all
GWM_MK4_RX_COUNTER = frozenset({0xA1, 0x13B, 0xC7, 0xB5})


def gwm_checksum(address: int, sig, d: bytearray) -> int:
  crc_byte = sig.start_bit // 8
  return checksum(d[crc_byte + 1:crc_byte + 8], GWM_RX_CRC[(address, crc_byte)])


def gwm_setup_signal(sig, dbc_name: str, line_num: int) -> None:
  if sig.name == "COUNTER":
    sig.max_counter = 14  # stock GWM ECUs count 0-14 and never send 15 (see next_counter)
