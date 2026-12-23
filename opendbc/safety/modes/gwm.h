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
#define GWM_HUD                 0x23DU
#define GWM_GEAR_STALK          0xC7U  // RX, MK4: gear stalk
// GEAR_STALK_POSITION (byte 1), as the lever sends it: each bit with its complement
#define GWM_GEAR_STALK_REST        0x0FU
#define GWM_GEAR_STALK_GENTLE      0x4BU
#define GWM_GEAR_STALK_DETENT      0x5AU
#define GWM_GEAR_STALK_UP          0x2DU
#define GWM_GEAR_STALK_FURTHER_UP  0x3CU
#define GWM_GAS_PEDAL           0xB5U  // RX, MK4: gas pedal
#define GWM_WHEEL_ACC_BUTTONS   0x254U // TX to CAMERA, MK4: set speed up

// CAN bus
#define GWM_MAIN_BUS    0U
#define GWM_CAMERA_BUS  2U

// The MK4 (gwm_mk4) differs from the MK3 in two ways: controls start on the DOWN detent of the gear stalk, not on 0xA1, and
// STEER_CMD carries an angle, not a torque.
// gwm_flex_engage adds a second gesture: a gentle DOWN released before the detent starts controls for steering only
// (gwm_flex_lat_only). In every mode the brake, any UP and a 0xA1 cancel end all of it, until a new gesture with the brake up.

// Every 8-byte block of a message carries its own CRC8 (poly 0x1D, first byte) and 0-14 counter (last byte, low nibble).
// This is the block of the signals used below; GWM_SPEED's rear wheels are in a second one.
#define GWM_SPEED_REAR_BLOCK  40U

static uint32_t gwm_checked_block(const CANPacket_t *msg) {
  uint32_t block = 0U;
  if ((msg->addr == GWM_RX_STEER_RELATED) || (msg->addr == GWM_GAS)) {
    block = 8U;
  } else if (msg->addr == GWM_GAS_PEDAL) {
    block = 24U;
  } else {
  }
  return block;
}

static uint8_t gwm_get_counter(const CANPacket_t *msg) {
  return msg->data[gwm_checked_block(msg) + 7U] & 0xFU;
}

static uint32_t gwm_get_checksum(const CANPacket_t *msg) {
  uint32_t chksum = msg->data[gwm_checked_block(msg)];
  if (msg->addr == GWM_SPEED) {
    chksum |= (uint32_t)msg->data[GWM_SPEED_REAR_BLOCK] << 8;
  }
  return chksum;
}

// over the 7 bytes after the CRC
static uint32_t gwm_block_crc(const CANPacket_t *msg, uint32_t block, uint8_t xor_out) {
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
  for (uint32_t i = 1U; i < 8U; i++) {
    crc = gwm_crc_lut[crc ^ msg->data[block + i]];
  }
  return (uint32_t)crc ^ (uint32_t)xor_out;
}

static uint32_t gwm_compute_checksum(const CANPacket_t *msg) {
  // one constant per block, from logged frames
  uint8_t xor_out = 0x7FU;  // GWM_SPEED
  if (msg->addr == GWM_ADAS_ACTIVATION) {
    xor_out = 0x2DU;
  } else if (msg->addr == GWM_RX_STEER_RELATED) {
    xor_out = 0x61U;
  } else if (msg->addr == GWM_GAS) {
    xor_out = 0x95U;
  } else if (msg->addr == GWM_BRAKE) {
    xor_out = 0xEEU;  // MK3 only
  } else if (msg->addr == GWM_GEAR_STALK) {
    xor_out = 0x22U;
  } else if (msg->addr == GWM_GAS_PEDAL) {
    xor_out = 0xFBU;
  } else {
  }

  uint32_t chksum = gwm_block_crc(msg, gwm_checked_block(msg), xor_out);
  if (msg->addr == GWM_SPEED) {
    chksum |= gwm_block_crc(msg, GWM_SPEED_REAR_BLOCK, 0x1AU) << 8;
  }
  return chksum;
}

// One of the lever's GEAR_STALK_POSITION codes
static bool gwm_gear_stalk_code(uint8_t position) {
  return (position == GWM_GEAR_STALK_REST) || (position == GWM_GEAR_STALK_GENTLE) ||
         (position == GWM_GEAR_STALK_DETENT) || (position == GWM_GEAR_STALK_UP) ||
         (position == GWM_GEAR_STALK_FURTHER_UP);
}

static void gwm_rx_hook(const CANPacket_t *msg) {
  // the MK4 leaves the MK3's gas signal at 0
  if (!safety_setup.gwm_mk4 && msg_matches(msg, GWM_GAS, GWM_MAIN_BUS)) {
    safety.gas_pressed = msg->data[9] > 0U;
  }
  // the MK4's GWM_BRAKE has no counter, so a frozen one goes unseen: this message has the brake too
  if (safety_setup.gwm_mk4 && msg_matches(msg, GWM_GAS_PEDAL, GWM_MAIN_BUS)) {
    safety.gas_pressed = msg->data[30] > 0U;
    safety.gwm_gas_pedal_brake = GET_BIT(msg, 216U);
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
    safety.gwm_brake = GET_BIT(msg, 11U);
  }
  safety.brake_pressed = safety.gwm_brake || safety.gwm_gas_pedal_brake;

  // EPS torque, for the MK3's torque limits
  if (!safety_setup.gwm_mk4 && msg_matches(msg, GWM_RX_STEER_RELATED, GWM_MAIN_BUS)) {
    int torque_meas_new = to_signed((((uint32_t)msg->data[13] & 0x7U) << 8) | msg->data[14], 11) + 548;
    update_sample(&safety.torque_meas, torque_meas_new);

    // increase torque_meas by 1 to be conservative on rounding
    safety.torque_meas.min--;
    safety.torque_meas.max++;
  }

  // state machine to enter and exit controls for button enabling
  if (msg_matches(msg, GWM_ADAS_ACTIVATION, GWM_MAIN_BUS)) {
    bool cancel_button = GET_BIT(msg, 46U);
    if (safety_setup.gwm_mk4) {
      // magnitude and direction, 0.1 deg
      uint32_t angle_raw = (((uint32_t)msg->data[1] & 0x3FU) << 7) | ((uint32_t)msg->data[2] >> 1);
      int angle_meas_new = (int)angle_raw;
      if ((msg->data[2] & 0x01U) != 0U) {
        angle_meas_new = -angle_meas_new;
      }
      update_sample(&safety.angle_meas, angle_meas_new);

      // engages on the gear stalk below; the UP detent's cancel ends everything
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

  // MK4: the gear stalk starts controls, only with the brake up, and any UP ends them
  if (safety_setup.gwm_mk4 && msg_matches(msg, GWM_GEAR_STALK, GWM_MAIN_BUS)) {
    // a light UP does not set the 0xA1 cancel
    bool stalk_up = GET_BIT(msg, 13U);
    if (stalk_up) {
      exit_controls();
    }
    // any other byte is neither a detent nor a release
    uint8_t position = msg->data[1];
    if (gwm_gear_stalk_code(position)) {
      uint8_t last = safety.gwm_gear_stalk_last;
      if ((position == GWM_GEAR_STALK_DETENT) && (last != GWM_GEAR_STALK_DETENT) && !safety.brake_pressed) {
        enter_controls();
        safety.gwm_flex_lat_only = false;
      }
      // only a release to rest: an UP ended controls above and arms nothing
      if (safety_setup.gwm_flex_engage && safety.gwm_gentle_pull && (position == GWM_GEAR_STALK_REST)) {
        enter_controls();
        safety.gwm_flex_lat_only = true;
      }
      bool pull_start = (last != GWM_GEAR_STALK_GENTLE) && (last != GWM_GEAR_STALK_DETENT);
      safety.gwm_gentle_pull = (position == GWM_GEAR_STALK_GENTLE) && (pull_start || safety.gwm_gentle_pull);
      safety.gwm_gear_stalk_last = position;
    }
  }
  // letting the lever go after the brake is no new gesture
  if (safety.brake_pressed) {
    safety.gwm_gentle_pull = false;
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
    .min_gas = 0,
    .inactive_gas = 0,
    .max_brake = 107,
  };

  static const LongitudinalLimits GWM_MK4_LONG_LIMITS = {
    .max_gas = 4769,
    .min_gas = 0,
    .inactive_gas = 0,
    .max_brake = 66,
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
    if (safety_setup.gwm_mk4) {
      // 0.1 deg, 0 is straight ahead
      uint32_t desired_angle_raw = (((uint32_t)msg->data[17] << 6) | ((uint32_t)msg->data[18] >> 2)) & 0x3FFFU;
      int desired_angle = from_offset(desired_angle_raw, 7796);
      // EPS_LKAS_ANGLE_ENABLE (byte 21): 0x3F commands the EPS to execute the angle, 0x1F is idle
      // EPS_LKAS_ANGLE_CFG (byte 22): authority, 0x81 (0%) to 0xE5 (100%); 0x81 while idle
      uint8_t angle_enable = msg->data[21];
      uint8_t angle_cfg = msg->data[22];
      bool steer_control_enabled = angle_enable == 0x3FU;
      const int max_angle = GWM_ANGLE_STEERING_LIMITS.max_angle;
      const int angle_last = safety.desired_angle_last;
      violation = steer_angle_cmd_checks_vm(desired_angle, steer_control_enabled, GWM_ANGLE_STEERING_LIMITS, GWM_ANGLE_STEERING_PARAMS);
      // the vehicle model allows any angle and any step at parking speeds. openpilot steps 1 deg at most
      const bool jump = steer_control_enabled && (safety_max_limit_check(desired_angle, max_angle, -max_angle) ||
                                                  safety_max_limit_check(desired_angle, angle_last + 50, angle_last - 50));
      violation = steer_angle_cmd_common_checks(violation || jump, desired_angle, steer_control_enabled, max_angle);
      if (steer_control_enabled) {
        violation |= (angle_cfg < 0x81U) || (angle_cfg > 0xE5U);
      } else {
        violation |= (angle_enable != 0x1FU) || (angle_cfg != 0x81U);
      }
      violation |= GET_BIT(msg, 125U);  // the MK3's torque request, never set on the MK4
    } else {
      int desired_torque = to_signed((((uint32_t)msg->data[12] & 0x7FU) << 3) | (((uint32_t)msg->data[13] & 0xE0U) >> 5), 10) + 1;
      bool steer_req = GET_BIT(msg, 125U);
      violation = steer_torque_cmd_checks(desired_torque, steer_req, GWM_TORQUE_STEERING_LIMITS);
    }
  }

  if (msg_matches(msg, GWM_LONG_CONTROL, GWM_MAIN_BUS)) {
    const LongitudinalLimits limits = safety_setup.gwm_mk4 ? GWM_MK4_LONG_LIMITS : GWM_LONG_LIMITS;
    // both counted from what the camera sends whenever it does neither: brake byte 181 on the MK3 and 140 on the MK4, lower
    // brakes; gas 192 on the MK3 and 0 on the MK4
    int brake = (safety_setup.gwm_mk4 ? 140 : 181) - (int)msg->data[13];
    int gas = from_offset((((uint32_t)msg->data[27] & 0x1FU) << 8) | msg->data[28], safety_setup.gwm_mk4 ? 0 : 192);
    violation = longitudinal_brake_checks(brake, limits) || longitudinal_gas_checks(gas, limits) || (brake < 0);

    // gas and brake each only with its own BRAKE_OR_GAS_REQ, so never both
    uint8_t request = msg->data[9] & 0x1FU;
    bool gas_request = request == 12U;
    // the MK4 holds a stop with 25, a brake request too
    bool brake_request = (request == 13U) || (request == 25U);
    violation |= !gas_request && (gas != limits.inactive_gas);
    violation |= !brake_request && (brake != 0);

    // no request at all while controls are off, the driver is on the gas or only steering is engaged. The standstill bit only
    // brakes
    violation |= (gas_request || brake_request) && (!get_longitudinal_allowed() || safety.gwm_flex_lat_only);
    violation |= !brake_request && GET_BIT(msg, 101U);
  }

  // the stalk to the camera: a cancel and no other button
  if (msg_matches(msg, GWM_ADAS_ACTIVATION, GWM_CAMERA_BUS)) {
    violation = (msg->data[5] != 0x40U) || (msg->data[6] != 0U);
  }

  // set speed up: only that bit, only to the camera and only while the ACC is engaged
  if (msg_matches(msg, GWM_WHEEL_ACC_BUTTONS, GWM_CAMERA_BUS)) {
    bool up_click = msg->data[2] == 0x10U;
    for (uint32_t i = 0U; i < 8U; i++) {
      if (i != 2U) {
        up_click = up_click && (msg->data[i] == 0U);
      }
    }
    violation = !up_click || !safety.controls_allowed || safety.gwm_flex_lat_only;
  }

  return !violation;
}

// RX checks shared by the MK3 and the MK4 (macro so the two arrays can't diverge). The camera's are the frames openpilot patches
// and sends on.
#define GWM_COMMON_RX_CHECKS                                                                                                                                                  \
  {.msg = {{GWM_ADAS_ACTIVATION, GWM_MAIN_BUS, 8, 100U, .max_counter = 14U, .ignore_quality_flag = true}, { 0 }, { 0 }}},  /* cruise state, angle */                          \
  {.msg = {{GWM_SPEED, GWM_MAIN_BUS, 64, 50U, .max_counter = 14U, .ignore_quality_flag = true}, { 0 }, { 0 }}},  /* speed */                                                  \
  {.msg = {{GWM_STEER_CMD, GWM_CAMERA_BUS, 64, 50U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},  /* stock steering cmd */  \
  {.msg = {{GWM_CRUISE, GWM_CAMERA_BUS, 64, 10U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},  /* CRUISE_STATE, ACC */      \
  {.msg = {{GWM_LONG_CONTROL, GWM_CAMERA_BUS, 64, 50U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},  /* long control */     \
  {.msg = {{GWM_HUD, GWM_CAMERA_BUS, 64, 20U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},  /* HUD */

static safety_config gwm_init(uint16_t param) {
  static const CanMsg GWM_TX_MSGS[] = {
    {GWM_ADAS_ACTIVATION, GWM_CAMERA_BUS, 8, .check_relay = false},  // Cancel command
    {GWM_RX_STEER_RELATED, GWM_CAMERA_BUS, 64, .check_relay = true},  // EPS steering feedback to camera
    {GWM_STEER_CMD, GWM_MAIN_BUS, 64, .check_relay = true},  // Steering command
    {GWM_HUD, GWM_MAIN_BUS, 64, .check_relay = true},  // HUD and dashboard
  };

  static const CanMsg GWM_LONG_TX_MSGS[] = {
    {GWM_ADAS_ACTIVATION, GWM_CAMERA_BUS, 8, .check_relay = false},  // Cancel command
    {GWM_RX_STEER_RELATED, GWM_CAMERA_BUS, 64, .check_relay = true},  // EPS steering feedback to camera
    {GWM_STEER_CMD, GWM_MAIN_BUS, 64, .check_relay = true},  // Steering command
    {GWM_LONG_CONTROL, GWM_MAIN_BUS, 64, .check_relay = true},  // Longitudinal control message from camera
    {GWM_HUD, GWM_MAIN_BUS, 64, .check_relay = true},  // HUD and dashboard
  };

  static const CanMsg GWM_MK4_LONG_TX_MSGS[] = {
    {GWM_ADAS_ACTIVATION, GWM_CAMERA_BUS, 8, .check_relay = false},  // Cancel command
    {GWM_RX_STEER_RELATED, GWM_CAMERA_BUS, 64, .check_relay = true},  // EPS steering feedback to camera
    {GWM_STEER_CMD, GWM_MAIN_BUS, 64, .check_relay = true},  // Steering command
    {GWM_LONG_CONTROL, GWM_MAIN_BUS, 64, .check_relay = true},  // Longitudinal control message from camera
    {GWM_HUD, GWM_MAIN_BUS, 64, .check_relay = true},  // HUD and dashboard
    {GWM_CRUISE, GWM_MAIN_BUS, 64, .check_relay = true},  // ACC cluster set speed and follow dashes
    {GWM_WHEEL_ACC_BUTTONS, GWM_CAMERA_BUS, 8, .check_relay = false},  // Set speed up click to camera
  };

  // CRCs and counters verified on three MK3s
  static const RxCheck gwm_rx_checks[] = {
    GWM_COMMON_RX_CHECKS
    {.msg = {{GWM_GAS, GWM_MAIN_BUS, 64, 100U, .max_counter = 14U, .ignore_quality_flag = true}, { 0 }, { 0 }}},  // gas pedal
    {.msg = {{GWM_BRAKE, GWM_MAIN_BUS, 64, 50U, .max_counter = 14U, .ignore_quality_flag = true}, { 0 }, { 0 }}},  // brake pedal
    {.msg = {{GWM_RX_STEER_RELATED, GWM_MAIN_BUS, 64, 50U, .max_counter = 14U, .ignore_quality_flag = true}, { 0 }, { 0 }}},  // EPS torque
  };

  // MK4: GWM_BRAKE has neither a CRC nor a counter; the others verified on 12.5 h of one car. An array of its own, as the MK3
  // has neither GWM_GEAR_STALK nor GWM_GAS_PEDAL.
  static const RxCheck gwm_mk4_rx_checks[] = {
    GWM_COMMON_RX_CHECKS
    {.msg = {{GWM_BRAKE, GWM_MAIN_BUS, 64, 50U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},  // brake pedal
    {.msg = {{GWM_GEAR_STALK, GWM_MAIN_BUS, 8, 20U, .max_counter = 14U, .ignore_quality_flag = true}, { 0 }, { 0 }}},  // engage gestures
    {.msg = {{GWM_GAS_PEDAL, GWM_MAIN_BUS, 64, 100U, .max_counter = 14U, .ignore_quality_flag = true}, { 0 }, { 0 }}},  // gas pedal
  };

  // these describe the car, so release builds read them too
  const uint16_t FLAG_GWM_MK4 = 2U;
  const uint16_t FLAG_GWM_FLEX_ENGAGE = 4U;
  safety_setup.gwm_longitudinal = false;
  safety_setup.gwm_mk4 = GET_FLAG(param, FLAG_GWM_MK4);
  safety_setup.gwm_flex_engage = safety_setup.gwm_mk4 && GET_FLAG(param, FLAG_GWM_FLEX_ENGAGE);
  safety.gwm_gear_stalk_last = GWM_GEAR_STALK_DETENT;  // a lever already held is not a new pull
#ifdef ALLOW_DEBUG
  const uint16_t FLAG_GWM_LONG_CONTROL = 1U;
  safety_setup.gwm_longitudinal = GET_FLAG(param, FLAG_GWM_LONG_CONTROL);
#endif

  // FIXME: cppcheck thinks that gwm_longitudinal is always false. This is not true
  // if ALLOW_DEBUG is defined but cppcheck is run without ALLOW_DEBUG
  // cppcheck-suppress knownConditionTrueFalse
  safety_config ret = safety_setup.gwm_longitudinal ? BUILD_SAFETY_CFG(gwm_rx_checks, GWM_LONG_TX_MSGS) : \
                                                      BUILD_SAFETY_CFG(gwm_rx_checks, GWM_TX_MSGS);
  if (safety_setup.gwm_mk4) {
    SET_RX_CHECKS(gwm_mk4_rx_checks, ret);
    // cppcheck-suppress knownConditionTrueFalse
    if (safety_setup.gwm_longitudinal) {
      SET_TX_MSGS(GWM_MK4_LONG_TX_MSGS, ret);
    }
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
