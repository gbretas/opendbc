#ifndef SAFETY_MODES_GWM_H
#define SAFETY_MODES_GWM_H

#include "opendbc/safety/declarations.h"

#define GWM_ADAS_ACTIVATION      0xA1U // RX from STEER_AND_AP_STALK
#define GWM_GAS                  0x60U // RX from CAR_OVERALL_SIGNALS
#define GWM_BRAKE               0x120U // RX from BRAKE2
#define GWM_SPEED               0x13BU // RX from WHEEL_SPEEDS
#define GWM_RX_STEER_RELATED    0x147U // RX from EPS to CAMERA
#define GWM_STEER_CMD           0x12BU // TX from OP to EPS
#define GWM_CRUISE              0x2ABU
#define GWM_LONG_CONTROL        0x143U // TX from OP to PCM
#define GWM_BLIND_SPOT          0x16FU
#define GWM_HUD                 0x23DU
#define GWM_GEAR_STALK          0xC7U  // RX, MK4 op-cruise: DOWN detent lever gesture (arms controls)
// GEAR_STALK_POSITION (byte 1) as the lever sends it: each bit with its complement (carstate's MK4_STALK_CODES). 0xC7's
// CRC algorithm is unknown and its counter is not checked, so a byte the lever never sends changes nothing but UP
#define GWM_GEAR_STALK_REST        0x0FU
#define GWM_GEAR_STALK_GENTLE      0x4BU
#define GWM_GEAR_STALK_DETENT      0x5AU
#define GWM_GEAR_STALK_UP          0x2DU
#define GWM_GEAR_STALK_FURTHER_UP  0x3CU
#define GWM_GAS_PEDAL           0xB5U  // RX, MK4: driver gas pedal (GAS_PEDAL_USER); 0x60 GAS_POSITION stays 0 on MK4
#define GWM_WHEEL_ACC_BUTTONS   0x254U // TX to CAMERA, MK4: wheel-scroll UP click so the camera set speed follows openpilot

// CAN bus
#define GWM_MAIN_BUS    0U
#define GWM_CAMERA_BUS  2U

// Mode state (safety_setup, set in gwm_init from the safety param):
//   gwm_op_cruise      MK4 owns its own cruise loop (FLAG_GWM_OP_CRUISE): arm controls on the DOWN-detent stalk gesture
//                      (GWM_GEAR_STALK) instead of the FURTHER_DOWN-only msg 161 bit47.
//   gwm_angle_control  MK4 steers by angle (FLAG_GWM_ANGLE_CONTROL): STEER_CMD carries a 14-bit angle at bytes 17-18
//                      instead of the MK3 10-bit torque at bytes 12-13.
// Runtime state (safety, zeroed on every mode change):
//   gwm_long_blocked   MK4 op-cruise: the panda's own ACC authorization, independent of selfdrived (MADS can engage
//                      steering only, so controls_allowed alone does not mean ACC was asked for). Starts blocked;
//                      every pressed brake frame blocks it (MADS keeps steering), and a fresh DOWN detent enters
//                      controls and, with the brake up, unblocks it. Controls come back only by a detent, so whatever
//                      ends them (any stalk UP, a 0xA1 cancel, heartbeat, RX, relay) needs no write here. These rules
//                      are deliberately coarse: carstate's (mk4_stalk) are strictly narrower (moving, in D, no brake
//                      or cancel anywhere in the card step) and read the same frames (same length, CRC and counter
//                      checks), so nothing here has to be copied into openpilot. Not covered (see mk4_stalk): a bad
//                      frame or a heartbeat drop ends controls here but not in openpilot, and a lost frame; in each,
//                      either both layers decide on the same last good values or this side is the one refusing ACC.
//   brake_keeps_controls  core flag (generic_rx_checks): the brake / regen does not exit controls. Set for MK4
//                      op-cruise only: lateral stays on, gwm_tx_hook rejects active longitudinal instead.
//   gwm_flex_engage    "Flex" engage mode (FLAG_GWM_FLEX_ENGAGE, MK4 op-cruise only). A gentle DOWN released short of the
//                      detent arms steering only (gwm_flex_lat_only): the brake keeps it, ACC stays blocked. A detent
//                      arms steering + ACC as above, but there the brake exits controls (brake_keeps_controls follows
//                      gwm_flex_lat_only). In both modes every pressed brake frame blocks ACC until the next detent.

// called only for the RX checks with a counter: GWM_SPEED and GWM_ADAS_ACTIVATION, both at byte 7 (0-14)
static uint8_t gwm_get_counter(const CANPacket_t *msg) {
  return msg->data[7] & 0xFU;
}

// 64-byte messages carry an independent CRC8 (poly 0x1D) per 8-byte block. GWM_RX_STEER_RELATED and
// GWM_GAS validate block B (bytes 8-15), where the EPS torque / gas signals used below live; GWM_SPEED and
// GWM_ADAS_ACTIVATION block A (byte 0). Called only for these four, the RX checks with a checksum.
static uint32_t gwm_get_checksum(const CANPacket_t *msg) {
  uint32_t chksum = msg->data[0];
  if ((msg->addr == GWM_RX_STEER_RELATED) || (msg->addr == GWM_GAS)) {
    chksum = msg->data[8];
  }
  return chksum;
}

static uint32_t gwm_compute_checksum(const CANPacket_t *msg) {
  // CRC-8 lookup table for poly 0x1D (MSB-first), same table as mg.h
  // generated with: python3 -c 'f=lambda c:[c:=((c<<1)^0x1D)&0xFF if c&0x80 else (c<<1)&0xFF for _ in range(8)][-1];print(",\n".join("    "+", ".join(f"0x{f(i):02X}U" for i in range(r,r+16)) for r in range(0,256,16)))'
  static const uint8_t gwm_crc_lut[256] = {
    0x00U, 0x1DU, 0x3AU, 0x27U, 0x74U, 0x69U, 0x4EU, 0x53U, 0xE8U, 0xF5U, 0xD2U, 0xCFU, 0x9CU, 0x81U, 0xA6U, 0xBBU,
    0xCDU, 0xD0U, 0xF7U, 0xEAU, 0xB9U, 0xA4U, 0x83U, 0x9EU, 0x25U, 0x38U, 0x1FU, 0x02U, 0x51U, 0x4CU, 0x6BU, 0x76U,
    0x87U, 0x9AU, 0xBDU, 0xA0U, 0xF3U, 0xEEU, 0xC9U, 0xD4U, 0x6FU, 0x72U, 0x55U, 0x48U, 0x1BU, 0x06U, 0x21U, 0x3CU,
    0x4AU, 0x57U, 0x70U, 0x6DU, 0x3EU, 0x23U, 0x04U, 0x19U, 0xA2U, 0xBFU, 0x98U, 0x85U, 0xD6U, 0xCBU, 0xECU, 0xF1U,
    0x13U, 0x0EU, 0x29U, 0x34U, 0x67U, 0x7AU, 0x5DU, 0x40U, 0xFBU, 0xE6U, 0xC1U, 0xDCU, 0x8FU, 0x92U, 0xB5U, 0xA8U,
    0xDEU, 0xC3U, 0xE4U, 0xF9U, 0xAAU, 0xB7U, 0x90U, 0x8DU, 0x36U, 0x2BU, 0x0CU, 0x11U, 0x42U, 0x5FU, 0x78U, 0x65U,
    0x94U, 0x89U, 0xAEU, 0xB3U, 0xE0U, 0xFDU, 0xDAU, 0xC7U, 0x7CU, 0x61U, 0x46U, 0x5BU, 0x08U, 0x15U, 0x32U, 0x2FU,
    0x59U, 0x44U, 0x63U, 0x7EU, 0x2DU, 0x30U, 0x17U, 0x0AU, 0xB1U, 0xACU, 0x8BU, 0x96U, 0xC5U, 0xD8U, 0xFFU, 0xE2U,
    0x26U, 0x3BU, 0x1CU, 0x01U, 0x52U, 0x4FU, 0x68U, 0x75U, 0xCEU, 0xD3U, 0xF4U, 0xE9U, 0xBAU, 0xA7U, 0x80U, 0x9DU,
    0xEBU, 0xF6U, 0xD1U, 0xCCU, 0x9FU, 0x82U, 0xA5U, 0xB8U, 0x03U, 0x1EU, 0x39U, 0x24U, 0x77U, 0x6AU, 0x4DU, 0x50U,
    0xA1U, 0xBCU, 0x9BU, 0x86U, 0xD5U, 0xC8U, 0xEFU, 0xF2U, 0x49U, 0x54U, 0x73U, 0x6EU, 0x3DU, 0x20U, 0x07U, 0x1AU,
    0x6CU, 0x71U, 0x56U, 0x4BU, 0x18U, 0x05U, 0x22U, 0x3FU, 0x84U, 0x99U, 0xBEU, 0xA3U, 0xF0U, 0xEDU, 0xCAU, 0xD7U,
    0x35U, 0x28U, 0x0FU, 0x12U, 0x41U, 0x5CU, 0x7BU, 0x66U, 0xDDU, 0xC0U, 0xE7U, 0xFAU, 0xA9U, 0xB4U, 0x93U, 0x8EU,
    0xF8U, 0xE5U, 0xC2U, 0xDFU, 0x8CU, 0x91U, 0xB6U, 0xABU, 0x10U, 0x0DU, 0x2AU, 0x37U, 0x64U, 0x79U, 0x5EU, 0x43U,
    0xB2U, 0xAFU, 0x88U, 0x95U, 0xC6U, 0xDBU, 0xFCU, 0xE1U, 0x5AU, 0x47U, 0x60U, 0x7DU, 0x2EU, 0x33U, 0x14U, 0x09U,
    0x7FU, 0x62U, 0x45U, 0x58U, 0x0BU, 0x16U, 0x31U, 0x2CU, 0x97U, 0x8AU, 0xADU, 0xB0U, 0xE3U, 0xFEU, 0xD9U, 0xC4U
  };
  uint8_t crc = 0x00U;
  // block A: CRC at byte 0 covers bytes 1-7 (GWM_SPEED, the default; called only for the four checksum RX checks)
  uint8_t xor_out = 0x7FU;
  uint32_t start = 1U;

  // xor_out constants derived from logged frames (routes 075b.../00000163 MK3, 04219e.../000000c3 MK4);
  // 0x61 and 0x95 are constant across both platforms
  if (msg->addr == GWM_ADAS_ACTIVATION) {
    xor_out = 0x2DU;
  } else if (msg->addr == GWM_RX_STEER_RELATED) {
    // block B: CRC at byte 8 covers bytes 9-15
    xor_out = 0x61U;
    start = 9U;
  } else if (msg->addr == GWM_GAS) {
    // block B: CRC at byte 8 covers bytes 9-15 (GAS_POSITION)
    xor_out = 0x95U;
    start = 9U;
  } else {
  }

  for (uint32_t i = start; i < (start + 7U); i++) {
    crc = gwm_crc_lut[crc ^ msg->data[i]];
  }
  return (uint32_t)crc ^ (uint32_t)xor_out;
}

// One of the lever's GEAR_STALK_POSITION codes
static bool gwm_gear_stalk_code(uint8_t position) {
  return (position == GWM_GEAR_STALK_REST) || (position == GWM_GEAR_STALK_GENTLE) ||
         (position == GWM_GEAR_STALK_DETENT) || (position == GWM_GEAR_STALK_UP) ||
         (position == GWM_GEAR_STALK_FURTHER_UP);
}

static void gwm_rx_hook(const CANPacket_t *msg) {
  // GAS_POSITION (MK3). MK4 never fills it (routes 1d4/1e8/1ec: always 0); its pedal is GAS_PEDAL_USER on 0xB5
  // byte 30, the signal carstate uses (100 Hz, matches carState.gasPressed frame for frame).
  if (!safety_setup.gwm_op_cruise && msg_matches(msg, GWM_GAS, GWM_MAIN_BUS)) {
    safety.gas_pressed = msg->data[9] > 0U;
  }
  if (safety_setup.gwm_op_cruise && msg_matches(msg, GWM_GAS_PEDAL, GWM_MAIN_BUS)) {
    safety.gas_pressed = msg->data[30] > 0U;
  }

  if (msg_matches(msg, GWM_SPEED, GWM_MAIN_BUS)) {
    uint32_t fl = (((uint32_t)msg->data[1] << 8) | msg->data[2]) & 0x1FFFU;
    uint32_t fr = (((uint32_t)msg->data[3] << 8) | msg->data[4]) & 0x1FFFU;
    uint32_t rl = (((uint32_t)msg->data[41] << 8) | msg->data[42]) & 0x1FFFU;
    uint32_t rr = (((uint32_t)msg->data[43] << 8) | msg->data[44]) & 0x1FFFU;
    uint32_t wheel_sum = fr + rr + rl + fl;
    float speed = ((float)wheel_sum / 4.0f) * 0.05924739f * KPH_TO_MS;
    safety.vehicle_moving = speed > 0.0f;
    UPDATE_VEHICLE_SPEED(speed);
  }

  if (msg_matches(msg, GWM_BRAKE, GWM_MAIN_BUS)) {
    safety.brake_pressed = GET_BIT(msg, 11U);
    if (safety.brake_pressed) {
      safety.gwm_long_blocked = true;
    }
  }

  // EPS motor torque (MK3 B_RX_EPS_TORQUE), for the MK3 torque limits only: the MK4 steers by angle and its DBC has
  // no such signal there (those bits are unmodeled on the MK4)
  if (!safety_setup.gwm_angle_control && msg_matches(msg, GWM_RX_STEER_RELATED, GWM_MAIN_BUS)) {
    int torque_meas_new = to_signed((((uint32_t)msg->data[13] & 0x7U) << 8) | msg->data[14], 11) + 548;
    update_sample(&safety.torque_meas, torque_meas_new);

    // increase torque_meas by 1 to be conservative on rounding
    safety.torque_meas.min--;
    safety.torque_meas.max++;
  }

  // state machine to enter and exit controls for button enabling
  if (msg_matches(msg, GWM_ADAS_ACTIVATION, GWM_MAIN_BUS)) {
    if (safety_setup.gwm_angle_control) {
      // STEERING_ANGLE (13|13@0+, 0.1 deg) is an unsigned magnitude; STEERING_DIRECTION (bit 16) gives the side.
      // Stored in 0.1 deg units to match the STEER_CMD angle command scale.
      uint32_t angle_raw = (((uint32_t)msg->data[1] & 0x3FU) << 7) | ((uint32_t)msg->data[2] >> 1);
      int angle_meas_new = (int)angle_raw;
      if ((msg->data[2] & 0x01U) != 0U) {
        angle_meas_new = -angle_meas_new;
      }
      update_sample(&safety.angle_meas, angle_meas_new);
    }

    // Cancel (UP / lateral button) always disarms. Brake disarms stock/MK3 cruise only.
    // MK4 OP_CRUISE: generic_rx_checks also skips brake (brake_keeps_controls) so controls_allowed survives the
    // pedal. gwm_tx_hook rejects active long from the brake until the next detent (gwm_long_blocked). If selfdrived
    // dies: heartbeat timeout; UP still disarms.
    bool cancel_button = GET_BIT(msg, 46U);
    if (safety_setup.gwm_op_cruise) {
      // MK4 engages on the GEAR_STALK detent below; the UP detent's cancel ends everything
      if (cancel_button) {
        exit_controls();
      }
    } else {
      // MK3: enter controls on the rising edge of the FURTHER_DOWN stalk gesture
      bool cruise_button = GET_BIT(msg, 47U);
      if (cruise_button && (safety.cruise_button_prev == 0U)) {
        safety.acc_main_on = true;
      }
      if (cancel_button || safety.brake_pressed) {
        safety.acc_main_on = false;
      }
      pcm_cruise_check(safety.acc_main_on);
      safety.cruise_button_prev = cruise_button ? 1U : 0U;
    }
  }

  // MK4 op-cruise: a fresh DOWN detent of the gear stalk enters controls (resetting the heartbeat count) and, with the
  // brake up, authorizes ACC; a gentle DOWN short of the detent is nothing (carstate's single engage gesture).
  // Cancel disarms via GWM_ADAS_ACTIVATION above (UP detent) and
  // STALK_UP here (any UP); brake does not (MADS keeps steering, gwm_tx_hook rejects active ACC instead).
  if (safety_setup.gwm_op_cruise && msg_matches(msg, GWM_GEAR_STALK, GWM_MAIN_BUS)) {
    // Any stalk UP turns everything off, as in carstate (mk4_stalk_cancel): a light tap sets only STALK_UP, the
    // 0xA1 cancel bit needs the UP detent (route 1b9).
    bool stalk_up = GET_BIT(msg, 13U);
    if (stalk_up) {
      exit_controls();
    }
    // a byte the lever never sends is no detent, and no release of a held one (Astra: a corrupt sample inside a
    // detent held past the brake release must not make the next detent frame a fresh edge)
    uint8_t position = msg->data[1];
    if (gwm_gear_stalk_code(position)) {
      bool stalk_detent = position == GWM_GEAR_STALK_DETENT;
      if (stalk_detent && !safety.gwm_gear_stalk_detent_prev) {
        enter_controls();
        // with the brake down, steering only (MADS); a detent held past the brake release has no new edge
        if (!safety.brake_pressed) {
          safety.gwm_long_blocked = false;
        }
      }
      safety.gwm_gear_stalk_detent_prev = stalk_detent;

      // Flex: a gentle DOWN released short of the detent arms steering only, ACC stays blocked; a detent reached
      // anywhere in the pull makes it steering + ACC, where the brake exits controls
      if (safety_setup.gwm_flex_engage) {
        if (stalk_detent) {
          safety.gwm_flex_pull_detent = true;
          safety.gwm_flex_lat_only = false;
        } else if (position == GWM_GEAR_STALK_GENTLE) {
          safety.gwm_flex_pull_gentle = true;
        } else {
          // only a release to rest: an UP (any UP code) ended controls above and arms nothing
          if ((position == GWM_GEAR_STALK_REST) && safety.gwm_flex_pull_gentle && !safety.gwm_flex_pull_detent) {
            enter_controls();
            safety.gwm_flex_lat_only = true;
            safety.gwm_long_blocked = true;
          }
          safety.gwm_flex_pull_gentle = false;
          safety.gwm_flex_pull_detent = false;
        }
        safety.brake_keeps_controls = safety.gwm_flex_lat_only;
      }
    }
  }
}

static bool gwm_tx_hook(const CANPacket_t *msg) {
  static const TorqueSteeringLimits GWM_TORQUE_STEERING_LIMITS = {
    .max_torque = 253,
    .max_rate_up = 4,
    .max_rate_down = 6,
    .max_torque_error = 80,
    .max_rt_delta = 100,
    .type = TorqueMotorLimited,
  };

  static const LongitudinalLimits GWM_LONG_LIMITS = {
    .max_gas = 4577,
    .min_gas = -10,
    .inactive_gas = 0,
    .max_brake = 107,
  };

  static const AngleSteeringLimits GWM_ANGLE_STEERING_LIMITS = {
    .max_angle = 3600,  // 360 deg, matches CarControllerParams.ANGLE_LIMITS.STEER_ANGLE_MAX
    .angle_deg_to_can = 10.0f,
    .frequency = 50U,
  };

  // NOTE: based off GWM_HAVAL_H6_MK4 CarSpecs to match openpilot
  static const AngleSteeringParams GWM_ANGLE_STEERING_PARAMS = {
    .slip_factor = -0.0006125939039679661f,  // calc_slip_factor(VM)
    .steer_ratio = 18.0f,
    .wheelbase = 2.738f,
  };

  bool violation = false;

  if (msg_matches(msg, GWM_STEER_CMD, GWM_MAIN_BUS)) {
    if (safety_setup.gwm_angle_control) {
      // MK4: 14-bit angle command (STEER_REQUEST 143|14@0+, factor 0.1, offset -779.6 deg).
      // Kept in 0.1 deg units; -7796 recenters the DBC offset so 0 = straight ahead.
      uint32_t desired_angle_raw = (((uint32_t)msg->data[17] << 6) | ((uint32_t)msg->data[18] >> 2)) & 0x3FFFU;
      int desired_angle = from_offset(desired_angle_raw, 7796);
      // EPS_LKAS_ANGLE_ENABLE (byte 21): 0x3F commands the EPS to execute the angle, 0x1F is idle
      // EPS_LKAS_ANGLE_CFG (byte 22): authority, 0x81 (0%) to 0xE5 (100%); 0x81 while idle
      uint8_t angle_enable = msg->data[21];
      uint8_t angle_cfg = msg->data[22];
      bool steer_control_enabled = angle_enable == 0x3FU;
      violation = steer_angle_cmd_checks_vm(desired_angle, steer_control_enabled, GWM_ANGLE_STEERING_LIMITS, GWM_ANGLE_STEERING_PARAMS);
      if (steer_control_enabled) {
        violation |= (angle_cfg < 0x81U) || (angle_cfg > 0xE5U);
      } else {
        violation |= (angle_enable != 0x1FU) || (angle_cfg != 0x81U);
      }
    } else {
      int desired_torque = to_signed((((uint32_t)msg->data[12] & 0x7FU) << 3) | (((uint32_t)msg->data[13] & 0xE0U) >> 5), 10) + 1;
      bool steer_req = GET_BIT(msg, 125U);
      violation = steer_torque_cmd_checks(desired_torque, steer_req, GWM_TORQUE_STEERING_LIMITS);
    }
  }

  if (msg_matches(msg, GWM_LONG_CONTROL, GWM_MAIN_BUS)) {
    const int GWM_BRAKE_RELEASED = 41;  // BRAKE_CMD -41, what the MK4 camera sends while it drives with gas
    uint8_t request = msg->data[9] & 0x1FU;  // BRAKE_OR_GAS_REQ
    int brake_raw = 181 - (int)msg->data[13];
    int gas_raw = from_offset((((uint32_t)msg->data[27] & 0x1FU) << 8) | msg->data[28], 192);
    // OP_CRUISE + user brake: keep lat (controls_allowed) but reject active ACC.
    // Expect a 1-2 frame rejection burst on every brake application: this fires the moment
    // brake_pressed goes high, while CC.longActive only drops after the selfdrived->controlsd
    // round trip, so in-flight active frames (gas mode sends BRAKE_CMD=-41, i.e. brake_raw=41)
    // are still on the wire. Benign, not a fault.
    // gwm_long_blocked extends this past the release, until the next detent (see the mode state above).
    if (safety_setup.gwm_op_cruise && (safety.brake_pressed || safety.gwm_long_blocked)) {
      violation = (gas_raw != GWM_LONG_LIMITS.inactive_gas) || (brake_raw != 0);
    } else {
      violation = longitudinal_brake_checks(brake_raw, GWM_LONG_LIMITS) || longitudinal_gas_checks(gas_raw, GWM_LONG_LIMITS);
    }

    // never gas and brake at once: each only with its own request, and nothing with any other
    if (request == 12U) {
      violation |= brake_raw > GWM_BRAKE_RELEASED;
    } else if (request == 13U) {
      violation |= gas_raw != GWM_LONG_LIMITS.inactive_gas;
    } else {
      violation |= (gas_raw != GWM_LONG_LIMITS.inactive_gas) || (brake_raw != 0);
    }
    violation |= brake_raw < 0;
  }

  // MK4 set-speed sync: only the AP_INCREASE_SPEED_COMMAND click (byte2 0x10, all else 0), only to the camera and
  // only while controls are allowed. Never a decrease, cancel or resume.
  if (msg_matches(msg, GWM_WHEEL_ACC_BUTTONS, GWM_CAMERA_BUS)) {
    bool up_click = msg->data[2] == 0x10U;
    for (uint32_t i = 0U; i < 8U; i++) {
      if (i != 2U) {
        up_click = up_click && (msg->data[i] == 0U);
      }
    }
    violation = !up_click || !safety.controls_allowed;
  }

  return !violation;
}

// Shared RX checks (hyundai-style macro so the two arrays can't diverge).
// BRAKE2 checksum stays ignored: its block-A xor is 0xEE on MK3 but not constant on MK4, and this safety
// mode is shared. Counters on GAS/BRAKE2/RX_STEER_RELATED ignored: logs show a systematic ~1/15 counter
// irregularity. GAS and RX_STEER_RELATED carry a block-B checksum (see gwm_compute_checksum).
#define GWM_COMMON_RX_CHECKS                                                                                                                                 \
  {.msg = {{GWM_ADAS_ACTIVATION, GWM_MAIN_BUS, 8, 100U, .max_counter = 14U, .ignore_quality_flag = true}, { 0 }, { 0 }}},  /* cruise state, angle */              \
  {.msg = {{GWM_SPEED, GWM_MAIN_BUS, 64, 50U, .max_counter = 14U, .ignore_quality_flag = true}, { 0 }, { 0 }}},  /* speed */                                      \
  {.msg = {{GWM_GAS, GWM_MAIN_BUS, 64, 50U, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},  /* gas pedal */                                \
  {.msg = {{GWM_BRAKE, GWM_MAIN_BUS, 64, 50U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},  /* brake2 */          \
  {.msg = {{GWM_RX_STEER_RELATED, GWM_MAIN_BUS, 64, 50U, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},  /* eps feedback */                \
  {.msg = {{GWM_STEER_CMD, GWM_CAMERA_BUS, 64, 50U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},  /* stock steering cmd */ \
  {.msg = {{GWM_CRUISE, GWM_CAMERA_BUS, 64, 10U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},  /* CRUISE_STATE, ACC */ \
  {.msg = {{GWM_LONG_CONTROL, GWM_CAMERA_BUS, 64, 50U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},  /* long control */ \
  {.msg = {{GWM_BLIND_SPOT, GWM_MAIN_BUS, 64, 50U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},  /* blind spot */      \
  {.msg = {{GWM_HUD, GWM_CAMERA_BUS, 64, 20U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},  /* HUD */

static safety_config gwm_init(uint16_t param) {
  static const CanMsg GWM_TX_MSGS[] = {
    {GWM_ADAS_ACTIVATION, GWM_CAMERA_BUS, 8, .check_relay = false},  // Cancel command
    {GWM_RX_STEER_RELATED, GWM_CAMERA_BUS, 64, .check_relay = true},  // EPS steering feedback to camera
    {GWM_STEER_CMD, GWM_MAIN_BUS, 64, .check_relay = true},  // Steering command
    {GWM_HUD, GWM_MAIN_BUS, 64, .check_relay = true},  // HUD and dashboard
  };

  // GWM_CRUISE (0x2AB ACC): MK4 OP_CRUISE re-TXes the camera frame onto main for the OEM cluster: untouched while
  // engaged (its MAC), the follow dashes cleared when not (create_acc_cluster_mk4).
  static const CanMsg GWM_LONG_TX_MSGS[] = {
    {GWM_ADAS_ACTIVATION, GWM_CAMERA_BUS, 8, .check_relay = false},  // Cancel command
    {GWM_RX_STEER_RELATED, GWM_CAMERA_BUS, 64, .check_relay = true},  // EPS steering feedback to camera
    {GWM_STEER_CMD, GWM_MAIN_BUS, 64, .check_relay = true},  // Steering command
    {GWM_LONG_CONTROL, GWM_MAIN_BUS, 64, .check_relay = true},  // Longitudinal control message from camera
    {GWM_HUD, GWM_MAIN_BUS, 64, .check_relay = true},  // HUD and dashboard
    {GWM_CRUISE, GWM_MAIN_BUS, 64, .check_relay = true},  // ACC cluster set-speed / follow dashes
    {GWM_WHEEL_ACC_BUTTONS, GWM_CAMERA_BUS, 8, .check_relay = false},  // MK4: set-speed UP click to camera
  };

  static const RxCheck gwm_rx_checks[] = {
    GWM_COMMON_RX_CHECKS
  };

  // MK4 op-cruise needs GWM_GEAR_STALK whitelisted so the rx hook is called for it (the arm lives there).
  // 20 Hz periodic on the main bus; checksum/counter algorithm not reverse-engineered, so ignore both.
  // Separate array so MK3 (which has no 0xC7) doesn't fault on a missing message.
  static const RxCheck gwm_op_cruise_rx_checks[] = {
    GWM_COMMON_RX_CHECKS
    {.msg = {{GWM_GEAR_STALK, GWM_MAIN_BUS, 8, 20U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},  // MK4: DOWN-detent engage gesture
    {.msg = {{GWM_GAS_PEDAL, GWM_MAIN_BUS, 64, 100U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},  // MK4: driver gas pedal
  };

  // OP_CRUISE and ANGLE_CONTROL describe the car (MK4), not an experimental feature: read them in release builds too,
  // or a release panda would run MK3 torque safety on the MK4 angle command. Only alpha longitudinal stays debug-only.
  const uint16_t FLAG_GWM_OP_CRUISE = 2U;
  const uint16_t FLAG_GWM_ANGLE_CONTROL = 4U;
  const uint16_t FLAG_GWM_FLEX_ENGAGE = 8U;
  safety_setup.gwm_longitudinal = false;
  safety_setup.gwm_op_cruise = GET_FLAG(param, FLAG_GWM_OP_CRUISE);
  safety_setup.gwm_angle_control = GET_FLAG(param, FLAG_GWM_ANGLE_CONTROL);
  safety_setup.gwm_flex_engage = safety_setup.gwm_op_cruise && GET_FLAG(param, FLAG_GWM_FLEX_ENGAGE);
  // Default mode (MADS): the brake ends ACC in selfdrived and here (gwm_long_blocked), not lateral. Flex: the brake
  // keeps only a steering-only engagement (set per pull in gwm_rx_hook)
  safety.brake_keeps_controls = safety_setup.gwm_op_cruise && !safety_setup.gwm_flex_engage;
  safety.gwm_long_blocked = true;  // no ACC before a detent (see the mode state above)
#ifdef ALLOW_DEBUG
  const uint16_t FLAG_GWM_LONG_CONTROL = 1U;
  safety_setup.gwm_longitudinal = GET_FLAG(param, FLAG_GWM_LONG_CONTROL);
#endif

  // FIXME: cppcheck thinks that gwm_longitudinal is always false. This is not true
  // if ALLOW_DEBUG is defined but cppcheck is run without ALLOW_DEBUG
  // cppcheck-suppress knownConditionTrueFalse
  safety_config ret = safety_setup.gwm_longitudinal ? BUILD_SAFETY_CFG(gwm_rx_checks, GWM_LONG_TX_MSGS) : \
                                                      BUILD_SAFETY_CFG(gwm_rx_checks, GWM_TX_MSGS);
  if (safety_setup.gwm_op_cruise) {
    SET_RX_CHECKS(gwm_op_cruise_rx_checks, ret);
  }
  return ret;
}

const safety_hooks gwm_hooks = {
  .init = gwm_init,
  .rx = gwm_rx_hook,
  .tx = gwm_tx_hook,
  .get_counter = gwm_get_counter,
  .get_checksum = gwm_get_checksum,
  .compute_checksum = gwm_compute_checksum,
};

#endif  // SAFETY_MODES_GWM_H
