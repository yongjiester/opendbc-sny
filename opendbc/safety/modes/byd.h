#pragma once

#include "opendbc/safety/safety_declarations.h"

#define BYD_CANADDR_IPB               0x1F0
#define BYD_CANADDR_ACC_MPC_STATE     0x316
#define BYD_CANADDR_ACC_EPS_STATE     0x318
#define BYD_CANADDR_ACC_HUD_ADAS      0x32D
#define BYD_CANADDR_ACC_CMD           0x32E
#define BYD_CANADDR_PCM_BUTTONS       0x3B0
#define BYD_CANADDR_DRIVE_STATE       0x242
#define BYD_CANADDR_PEDAL             0x342
#define BYD_CANADDR_CARSPEED          0x121
#define BYD_CANADDR_LKAS_ANGLE_CMD    0x1E2
#define BYD_CANADDR_STEER_TORQUE_ANG  0x1FC
#define BYD_CANADDR_STEER_MODULE      0x11F

#define BYD_CANBUS_ESC  0
#define BYD_CANBUS_MRR  1
#define BYD_CANBUS_MPC  2

static bool byd_eps_cruiseactivated = false;

typedef enum {
  HAN_TANG_DMEV,
  TANG_DMI,
  SONG_PLUS_DMI,
  QIN_PLUS_DMI,
  YUAN_PLUS_DMI_ATTO3,
  SONG_PLUS_25
} BydPlatform;
static BydPlatform byd_platform;

static void byd_rx_hook(const CANPacket_t *msg) {
  int bus = msg->bus;
  int addr = msg->addr;
  if (bus == BYD_CANBUS_ESC) {
    if (addr == BYD_CANADDR_PEDAL) {
      gas_pressed = (msg->data[0] != 0U);
      brake_pressed = (msg->data[1]!= 0U);
    } else if (addr == BYD_CANADDR_CARSPEED) {
      int speed_raw = (((msg->data[1] & 0x0FU) << 8) | msg->data[0]);
      vehicle_moving = (speed_raw != 0);
      // Song25 VEHICLE_SPEED scale 0.0725 kph; Han display pulse differs — only update VM speed for Song25
      if (byd_platform == SONG_PLUS_25) {
        UPDATE_VEHICLE_SPEED(((float)speed_raw) * 0.0725f * KPH_TO_MS);
      }
    } else if (addr == BYD_CANADDR_ACC_EPS_STATE) {
      byd_eps_cruiseactivated = GET_BIT(msg, 1U) != 0U; // CruiseActivated
      int torque_motor = (((msg->data[2] & 0x0FU) << 8) | msg->data[1]); // MainTorque
      if ( torque_motor >= 2048 )
        torque_motor -= 4096;
      update_sample(&torque_meas, torque_motor);
    } else if ((addr == BYD_CANADDR_STEER_TORQUE_ANG) && (byd_platform == SONG_PLUS_25)) {
      // Song25 EPS feedback 0x1FC
      byd_eps_cruiseactivated = GET_BIT(msg, 1U) != 0U; // Cruise_Activated
      pcm_cruise_check(byd_eps_cruiseactivated);

      // Steer_Torque_Sensor: bits 4..15, signed 12, scale 0.1 → store raw for override
      int torque_driver_new = (msg->data[0] >> 4) | ((int)msg->data[1] << 4);
      torque_driver_new = to_signed(torque_driver_new, 12);
      update_sample(&torque_driver, torque_driver_new);
    } else if ((addr == BYD_CANADDR_STEER_MODULE) && (byd_platform == SONG_PLUS_25)) {
      // STEER_ANGLE: LE signed 16 @ bit0, 0.1 deg; negate to match OP / TX sign
      int angle_meas_new = msg->data[0] | ((int)msg->data[1] << 8);
      angle_meas_new = to_signed(angle_meas_new, 16) * -1; // CAN scale = 0.1 deg
      update_sample(&angle_meas, angle_meas_new);
    }
    else {
      //empty
    }
  } else if (bus == BYD_CANBUS_MPC) {
    if ((addr == BYD_CANADDR_ACC_HUD_ADAS) && (byd_platform != SONG_PLUS_25)) {
      unsigned int accstate = ((msg->data[2] >> 3) & 0x07U);
      bool cruise_engaged = (accstate == 3U) || (accstate == 5U); // 3=acc_active, 5=user force accel
      pcm_cruise_check(cruise_engaged);
    }
  }
  else {
    //empty
  }
}


static bool byd_tx_hook(const CANPacket_t *msg) {
  const TorqueSteeringLimits HAN_DMEV_STEERING_LIMITS = {
    .max_torque = 300,
    .max_rate_up = 17,
    .max_rate_down = 17,
    .max_torque_error = 80,
    .max_rt_delta = 243,
    .type = TorqueMotorLimited,
  };
  const TorqueSteeringLimits TANG_DMI_STEERING_LIMITS = { //values to be check
    .max_torque = 300,
    .max_rate_up = 17,
    .max_rate_down = 17,
    .max_rt_delta = 243,
    .max_torque_error = 80,
    .type = TorqueMotorLimited,
  };
  const TorqueSteeringLimits SONG_STEERING_LIMITS = { //values to be check
    .max_torque = 300,
    .max_rate_up = 17,
    .max_rate_down = 17,
    .max_rt_delta = 243,
    .max_torque_error = 80,
    .type = TorqueMotorLimited,
  };
  const TorqueSteeringLimits QIN_STEERING_LIMITS = { //values to be check
    .max_torque = 300,
    .max_rate_up = 17,
    .max_rate_down = 17,
    .max_rt_delta = 243,
    .max_torque_error = 80,
    .type = TorqueMotorLimited,
  };
  const TorqueSteeringLimits YUAN_ATTO3_STEERING_LIMITS = { //values to be check
    .max_torque = 300,
    .max_rate_up = 17,
    .max_rate_down = 17,
    .max_rt_delta = 243,
    .max_torque_error = 80,
      .type = TorqueMotorLimited,
  };

  // Song25: LKAS_Output 0.1 deg/bit → angle_deg_to_can = 10
  const AngleSteeringLimits SONG25_ANGLE_LIMITS = {
    .max_angle = 900,            // ±90 deg
    .angle_deg_to_can = 10.0f,
    .angle_rate_up_lookup = {
      {0., 5., 15.},
      {2.0, 0.5, 0.15}
    },
    .angle_rate_down_lookup = {
      {0., 5., 15.},
      {2.0, 1.0, 0.3}
    },
  };

  bool tx = true;
  int bus = msg->bus;

  if (bus == BYD_CANBUS_ESC) {
    int addr = msg->addr;
    if ((addr == BYD_CANADDR_ACC_MPC_STATE) && (byd_platform != SONG_PLUS_25)) {
      int desired_torque = ((msg->data[3] & 0x07U) << 8U) | msg->data[2]; // MainTorque
      bool steer_req = GET_BIT(msg, 28U) && byd_eps_cruiseactivated; //LKAS_Active
      if ( desired_torque >= 1024 )
        desired_torque -= 2048;
      const TorqueSteeringLimits limits = (byd_platform == HAN_TANG_DMEV) ? HAN_DMEV_STEERING_LIMITS :
                                          (byd_platform == TANG_DMI) ? TANG_DMI_STEERING_LIMITS :
                                          (byd_platform == SONG_PLUS_DMI) ? SONG_STEERING_LIMITS :
                                          (byd_platform == QIN_PLUS_DMI) ? QIN_STEERING_LIMITS : YUAN_ATTO3_STEERING_LIMITS;

      if (steer_torque_cmd_checks(desired_torque, steer_req, limits)) {
        tx = false;
      }
    } else if ((addr == BYD_CANADDR_LKAS_ANGLE_CMD) && (byd_platform == SONG_PLUS_25)) {
      // LKAS_Output: LE signed 16 @ bit 24 (bytes 3-4), scale 0.1 deg
      int desired_angle = msg->data[3] | ((int)msg->data[4] << 8);
      desired_angle = to_signed(desired_angle, 16);
      bool steer_control_enabled = (GET_BIT(msg, 21U) != 0U) && byd_eps_cruiseactivated;

      if (steer_angle_cmd_checks(desired_angle, steer_control_enabled, SONG25_ANGLE_LIMITS)) {
        tx = false;
      }
    }

  }

  return tx;
}

static bool byd_fwd_hook(int bus, int addr) {
  bool block_msg = false;

  if (byd_platform == SONG_PLUS_25) {
    // Block camera 0x1E2 → ESC so OP is sole angle source; leave 0x316 stock for ICC mode
    if ((bus == BYD_CANBUS_MPC) && (addr == BYD_CANADDR_LKAS_ANGLE_CMD)) {
      block_msg = true;
    }
  } else {
    const bool is_lkas = ((addr == BYD_CANADDR_ACC_MPC_STATE) || (addr == BYD_CANADDR_ACC_CMD));
    const bool is_eps = (addr == BYD_CANADDR_ACC_EPS_STATE);

    if ( ((bus == BYD_CANBUS_ESC) && is_eps) || ((bus == BYD_CANBUS_MPC) && is_lkas) ) {
      block_msg = true;
    }
  }

  return block_msg;
}

static safety_config byd_init(uint16_t param) {

  const uint32_t FLAG_HAN_TANG_DMEV = 0x1U;
  const uint32_t FLAG_TANG_DMI = 0x2U;
  const uint32_t FLAG_SONG_PLUS_DMI = 0x4U;
  const uint32_t FLAG_QIN_PLUS_DMI = 0x8U;
  const uint32_t FLAG_YUAN_PLUS_DMI_ATTO3 = 0x10U;
  const uint32_t FLAG_SONG_PLUS_25 = 0x20U;

  static const CanMsg BYD_HAN_DMEV_TX_MSGS[] = {
    {BYD_CANADDR_ACC_CMD,         BYD_CANBUS_ESC, 8, .check_relay = false},
    {BYD_CANADDR_ACC_MPC_STATE,   BYD_CANBUS_ESC, 8, .check_relay = true},
    {BYD_CANADDR_ACC_EPS_STATE,   BYD_CANBUS_MPC, 8, .check_relay = false},
  };

  static const CanMsg BYD_YUANPLUS_ATTO3_TX_MSGS[] = {
    {BYD_CANADDR_ACC_CMD,         BYD_CANBUS_ESC, 8, .check_relay = false},
    {BYD_CANADDR_ACC_MPC_STATE,   BYD_CANBUS_ESC, 8, .check_relay = true},
    {BYD_CANADDR_ACC_EPS_STATE,   BYD_CANBUS_MPC, 8, .check_relay = false},
  };

  static const CanMsg BYD_SONG25_TX_MSGS[] = {
    {BYD_CANADDR_LKAS_ANGLE_CMD,  BYD_CANBUS_ESC, 8, .check_relay = true},
  };

  static RxCheck byd_han_dmev_rx_checks[] = {
    {.msg = {{BYD_CANADDR_ACC_EPS_STATE,    BYD_CANBUS_ESC, 8, 50U, .ignore_checksum = true, .ignore_counter = true}, { 0 }, { 0 }}},
    {.msg = {{BYD_CANADDR_CARSPEED,         BYD_CANBUS_ESC, 8, 50U, .ignore_checksum = true, .ignore_counter = true}, { 0 }, { 0 }}},
    // {.msg = {{BYD_CANADDR_IPB,              BYD_CANBUS_ESC, 8, 50U, .ignore_checksum = true, .ignore_counter = true}, { 0 }, { 0 }}},
    {.msg = {{BYD_CANADDR_DRIVE_STATE,      BYD_CANBUS_ESC, 8, 50U, .ignore_checksum = true, .ignore_counter = true}, { 0 }, { 0 }}},
    {.msg = {{BYD_CANADDR_ACC_HUD_ADAS,     BYD_CANBUS_MPC, 8, 50U, .ignore_checksum = true, .ignore_counter = true}, { 0 }, { 0 }}},
  };

  // static RxCheck byd_yuanplus_atto3_rx_checks[] = {
  //   {.msg = {{BYD_CANADDR_ACC_EPS_STATE,    BYD_CANBUS_ESC, 8, 50U, .ignore_checksum = true, .ignore_counter = true}, { 0 }, { 0 }}},
  //   {.msg = {{BYD_CANADDR_IPB,              BYD_CANBUS_ESC, 8, 50U, .ignore_checksum = true, .ignore_counter = true}, { 0 }, { 0 }}},
  //   {.msg = {{BYD_CANADDR_DRIVE_STATE,      BYD_CANBUS_ESC, 8, 50U, .ignore_checksum = true, .ignore_counter = true}, { 0 }, { 0 }}},
  // };

  static RxCheck byd_song25_rx_checks[] = {
    {.msg = {{BYD_CANADDR_STEER_TORQUE_ANG, BYD_CANBUS_ESC, 8, 50U, .ignore_checksum = true, .ignore_counter = true}, { 0 }, { 0 }}},
    {.msg = {{BYD_CANADDR_STEER_MODULE,     BYD_CANBUS_ESC, 5, 100U, .ignore_checksum = true, .ignore_counter = true}, { 0 }, { 0 }}},
    {.msg = {{BYD_CANADDR_CARSPEED,         BYD_CANBUS_ESC, 8, 50U, .ignore_checksum = true, .ignore_counter = true}, { 0 }, { 0 }}},
    {.msg = {{BYD_CANADDR_PEDAL,            BYD_CANBUS_ESC, 8, 50U, .ignore_checksum = true, .ignore_counter = true}, { 0 }, { 0 }}},
    {.msg = {{BYD_CANADDR_DRIVE_STATE,      BYD_CANBUS_ESC, 8, 50U, .ignore_checksum = true, .ignore_counter = true}, { 0 }, { 0 }}},
  };

  safety_config ret;

  bool use_han_dm = GET_FLAG(param, FLAG_HAN_TANG_DMEV);
  bool use_tang_dmi = GET_FLAG(param, FLAG_TANG_DMI);
  bool use_song = GET_FLAG(param, FLAG_SONG_PLUS_DMI);
  bool use_qin = GET_FLAG(param, FLAG_QIN_PLUS_DMI);
  bool use_yuan = GET_FLAG(param, FLAG_YUAN_PLUS_DMI_ATTO3);
  bool use_song25 = GET_FLAG(param, FLAG_SONG_PLUS_25);

  if (use_song25) {
    byd_platform = SONG_PLUS_25;
    ret = BUILD_SAFETY_CFG(byd_song25_rx_checks, BYD_SONG25_TX_MSGS);
  } else if(use_han_dm) {
    byd_platform = HAN_TANG_DMEV;
    ret = BUILD_SAFETY_CFG(byd_han_dmev_rx_checks, BYD_HAN_DMEV_TX_MSGS);
  } else if (use_tang_dmi || use_song || use_qin) {
    byd_platform = TANG_DMI;
    ret = BUILD_SAFETY_CFG(byd_han_dmev_rx_checks, BYD_HAN_DMEV_TX_MSGS);
  } else if (use_yuan) {
    byd_platform = YUAN_PLUS_DMI_ATTO3;
    static RxCheck byd_yuanplus_atto3_rx_checks[] = {
      {.msg = {{BYD_CANADDR_ACC_EPS_STATE,    BYD_CANBUS_ESC, 8, 50U, .ignore_checksum = true, .ignore_counter = true}, { 0 }, { 0 }}},
      {.msg = {{BYD_CANADDR_IPB,              BYD_CANBUS_ESC, 8, 50U, .ignore_checksum = true, .ignore_counter = true}, { 0 }, { 0 }}},
      {.msg = {{BYD_CANADDR_DRIVE_STATE,      BYD_CANBUS_ESC, 8, 50U, .ignore_checksum = true, .ignore_counter = true}, { 0 }, { 0 }}},
    }; //why should I write such an ugly code just to comply with misra?
    ret = BUILD_SAFETY_CFG(byd_yuanplus_atto3_rx_checks, BYD_YUANPLUS_ATTO3_TX_MSGS);
  } else {
    //should not reach here
    byd_platform = HAN_TANG_DMEV;
    ret = BUILD_SAFETY_CFG(byd_han_dmev_rx_checks, BYD_HAN_DMEV_TX_MSGS);
  }

  return ret;
}

const safety_hooks byd_hooks = {
  .init = byd_init,
  .rx = byd_rx_hook,
  .tx = byd_tx_hook,
  .fwd = byd_fwd_hook,
};
