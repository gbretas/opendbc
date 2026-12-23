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
GAS_MAX = 4577
BRAKE_MAX = 107
BRAKE_RELEASED = 41  # brake counts (-BRAKE_CMD) with the brake released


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
                                    regen: bool, braking: bool):
  """MK4: the camera's ACC_CMD (0x143) with our gas or brake. Everything else stays the camera's, its counters and MAC
  (bytes 56-63) included.

    byte 9 low 5 bits           BRAKE_OR_GAS_REQ
    bytes 10-12 (18 bits)       BRAKE_GAS_STATE_2
    byte 12 bit 5               STANDSTILL
    byte 13                     BRAKE_CMD, offset -181
    bytes 27-28 low 13 bits     GAS_CMD, offset -192
    bytes 29-31 (20 bits)       BRAKE_GAS_STATE
    bytes 8, 24                 CRC of the 7 bytes that follow

  The powertrain takes brake or gas from the two STATE fields, not from the request: with a brake request over a copied
  gas state the e-motor stays in drive and never regenerates. `regen` is that state (carcontroller's MK4_REGEN_*)."""
  b = bytearray(acc_cmd_stock_raw)
  brake_cmd = gas_cmd = 0
  if active:
    # BRAKE_CMD stays at the released baseline in gas mode, as the camera sends it: 0 there braked under the gas
    brake_cmd = -BRAKE_RELEASED
    if braking:
      brake_cmd += round(accel * (BRAKE_MAX - BRAKE_RELEASED))
    else:
      gas_cmd = round(np.interp(accel, [0., 1.], [0, GAS_MAX]))
    b[9] = (b[9] & 0xE0) | (REQ_BRAKE if braking else REQ_GAS)
    b[10:12] = b"\x7F\xFF"
    b[12] = (0x00 if regen else 0x80) | (0x20 if braking and standstill else 0x00) | (b[12] & 0x1F)
    b[29:31] = b"\x00\x00" if regen else b"\x80\x00"
    b[31] &= 0x0F
  b[13] = brake_cmd + 181
  gas_raw = gas_cmd + 192
  b[27] = (b[27] & 0xE0) | (gas_raw >> 8)
  b[28] = gas_raw & 0xFF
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
    "B_COUNTER",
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


def create_hud_command(packer, CAN: CanBus, hud_stock_values, steer_required, is_mk4: bool, hud_stock_raw: bytes | None = None,
                       lkas_standby: bool = False):
  # MK4: packer rebuild of LATERAL_STATE zeros most of the 64-byte camera frame (route 00000020:
  # bytes 8/15/16/17/23/… always differ). Cluster chrome likely needs that shell. Patch LKAS only.
  if is_mk4 and hud_stock_raw is not None and len(hud_stock_raw) >= 24:
    b = bytearray(hud_stock_raw)
    if steer_required:
      # LKAS_STATE=5 packs as bits 3-5 of byte17 (0x28); keep other chrome bits from camera.
      b[17] = (b[17] & ~0x38) | 0x28
    elif lkas_standby and (b[17] & 0x38) == 0:
      # After a full disengage show LKAS_STATE 1 instead of the camera's idle 0: 5 -> 0 sets off the
      # cluster take-over alarm (route 1b5). Camera-owned states (drift-out warnings) still pass through.
      b[17] = (b[17] & ~0x38) | 0x08
    b[16] = checksum(bytes(b[17:24]), 0x66)
    return 0x23D, bytes(b), CAN.main

  values = {s: hud_stock_values[s] for s in [
    "BYPASSME_1",
    "BYPASSME_2",
    "BY_PASSME",
    "COUNTER",
    "BYPASSME_3",
    "BYPASSME_4",
    "BYPASSME_5",
    "BYPASSME_6",
  ]}
  # CRUISE_STATE (MK3) / BYPASSME_CRUISE (MK4) is a camera-owned field we don't control;
  # forward it untouched so the rebuilt frame matches the OEM idle frame byte-for-byte.
  if is_mk4:
    values["BYPASSME_CRUISE"] = hud_stock_values["BYPASSME_CRUISE"]
  else:
    values["CRUISE_STATE"] = hud_stock_values["CRUISE_STATE"]

  values |= {
    "LKAS_STATE": 5 if steer_required else (1 if lkas_standby and hud_stock_values["LKAS_STATE"] == 0
                                            else hud_stock_values["LKAS_STATE"]),
  }

  data = packer.make_can_msg("LATERAL_STATE", 0, values)[1]
  values["CRC_X66"] = checksum(data[17:24], 0x66)

  return packer.make_can_msg("LATERAL_STATE", CAN.main, values)


def create_speed_up_click_mk4(CAN: CanBus):
  """One wheel-scroll UP click (WHEEL_ACC_BUTTONS 0x254, AP_INCREASE_SPEED_COMMAND) to the camera. A real click is a
  single 0x254 frame with byte2 0x10 among all-zero ones (route 1e8); no counter or checksum. Panda allows only
  this payload, only to the camera and only while controls are allowed."""
  return 0x254, bytes([0, 0, 0x10, 0, 0, 0, 0, 0]), CAN.camera


def create_acc_cluster_mk4(CAN: CanBus, acc_stock_raw: bytes, active: bool = False, cancel_demote: bool = False,
                          hide_exit_chime: bool = False):
  """Re-TX the camera's ACC (0x2AB) onto the main bus for the OEM cluster (the panda blocks the camera's own frame).

  While ACC is engaged (gas override included) the camera's frame goes byte-for-byte. It ends in a freshness counter
  and a 48-bit MAC (b56..63) we cannot recompute, and the cluster drew the ICC icon / Vmax only in the sessions where
  our engaged frames matched the camera's (routes 1c8/1c9/1d4/1e6). Whether the cluster really checks the MAC is not
  proven (route 1b5: an edited frame did silence the exit alarm); passing the frame through is the simple choice.

  Otherwise (openpilot off or steering only) the frame is masked, with its CRC1 (byte16 = crc8(bytes[17:24], xor=0x40),
  600/600 frames, route 00000008) recomputed:
    b21 low 3 bits (dashes) = 0: OEM "disabled", no ICC icon (the camera keeps reporting "available" with a frozen
      set speed, which the cluster draws as ICC on); the state byte is left alone, so nothing new chimes.
    cancel_demote: b18 0x0a -> 0x12, see CarController.update_quiet_cancel.
    hide_exit_chime: b17 0x04 cleared, see CarController.update_quiet_cancel.
  """
  if active:
    return 0x2AB, bytes(acc_stock_raw), CAN.main
  b = bytearray(acc_stock_raw)
  if cancel_demote:
    # Quiet-cancel grace (~2 s after disengage): the camera steps 0x1a -> 0x0a (~0.1 s) -> 0x12
    # (~1.7 s) and the cluster dual-beeps — one beep per transition (routes 1f/20, identical with
    # or without blinker). Overwrite the standby step and land directly on the camera's final
    # state 2 so the cluster sees a single activated->0x12 transition.
    b[18] = (b[18] & ~0x3F) | 0x12
  b[21] &= ~0x07
  if hide_exit_chime:
    # b17 0x04 = camera's "ACC exited" notice; the cluster chimes on it (see CarController.update_quiet_cancel)
    b[17] &= ~0x04
  b[16] = checksum(bytes(b[17:24]), 0x40)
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
# address -> (first covered byte, xor_out); each CRC sits in the byte before the 7 bytes it covers.
GWM_RX_CRC = {0xA1: (1, 0x2D), 0x13B: (1, 0x7F), 0x147: (9, 0x61), 0x60: (9, 0x95)}
# the RX-checked messages whose counter the panda checks (gwm_get_counter)
GWM_RX_COUNTER = frozenset({0xA1, 0x13B})


def gwm_checksum(address: int, sig, d: bytearray) -> int:
  start, xor_out = GWM_RX_CRC[address]
  return checksum(d[start:start + 7], xor_out)


def gwm_setup_signal(sig, dbc_name: str, line_num: int) -> None:
  if sig.name == "COUNTER":
    sig.max_counter = 14  # stock GWM ECUs count 0-14 and never send 15 (see next_counter)
