#pragma once

#include "opendbc/safety/declarations.h"

// Safety-relevant CAN messages for Ford vehicles.
#define FORD_EngBrakeData          0x165U   // RX from PCM, for driver brake pedal and cruise state
#define FORD_EngVehicleSpThrottle  0x204U   // RX from PCM, for driver throttle input
#define FORD_DesiredTorqBrk        0x213U   // RX from ABS, for standstill state
#define FORD_BrakeSysFeatures      0x415U   // RX from ABS, for vehicle speed
#define FORD_EngVehicleSpThrottle2 0x202U   // RX from PCM, for second vehicle speed
#define FORD_Yaw_Data_FD1          0x91U    // RX from RCM, for yaw rate
#define FORD_SteeringPinion_Data   0x7EU    // RX from PSCM, optional angle_meas source (STEER_ANGLE_CURVATURE)
#define FORD_Steering_Data_FD1     0x083U   // TX by OP, various driver switches and LKAS/CC buttons
#define FORD_ACCDATA               0x186U   // TX by OP, ACC controls
#define FORD_ACCDATA_2             0x187U   // RX from the camera (bus 2), CMBB (AEB) brake requests
#define FORD_ACCDATA_3             0x18AU   // TX by OP, ACC/TJA user interface
#define FORD_Lane_Assist_Data1     0x3CAU   // TX by OP, Lane Keep Assist
#define FORD_LateralMotionControl  0x3D3U   // TX by OP, Lateral Control message
#define FORD_LateralMotionControl2 0x3D6U   // TX by OP, alternate Lateral Control message
#define FORD_IPMA_Data             0x3D8U   // TX by OP, IPMA and LKAS user interface
#define FORD_Personality_Data_FD1  0x3E0U   // TX by OP on bus 2, menu request: adaptive cruise off to cancel, then back on
#define FORD_Lead_Request          0x540U   // TX by OP on bus 3 (never sent on CAN): synthetic lead for TRON alpha long
#define FORD_MRR_Detection_017     0x130U   // RX from front radar (bus 1), first 64-byte frame for synthetic lead reply
#define FORD_MRR_Detection_021     0x134U   // RX from front radar (bus 1), last 64-byte fallback frame (0x130..0x134)

// CAN bus numbers.
#define FORD_MAIN_BUS  0U
#define FORD_RADAR_BUS 1U
#define FORD_CAM_BUS   2U

// TRON alpha longitudinal: the synthetic lead goes in the last of the six 9-byte detections of 0x130..0x134.
// A detection's bytes: 0 valid (bit 0) and amplitude + 64 (bits 1-7); 1-2 range rate << 2 and two flags;
// 3-4 range << 2 and azimuth confidence; 5-6 azimuth << 2, host clutter and non-driving target flags;
// 7 super resolution and unnamed bits; 8 an unnamed flag (bit 0) and unused bits
#define FORD_LEAD_SLOT 45U
// Synthetic lead bounds in radar wire steps: range 3.5..120 m (0.015625 m/step), range rate -2.5..+5 m/s
// (0.015625 m/s/step, offset -128), azimuth within +/-0.35 rad of straight ahead (0.0003834 rad/step, offset -3.1416).
// TRON hybrid: the lead is only for empty-road low-speed stops, so it never comes closer than 3.5 m, never closes
// faster than 2.5 m/s and is refused above FORD_LEAD_MAX_SPEED
#define FORD_LEAD_MIN_RANGE 224           // 3.5 m
#define FORD_LEAD_MAX_RANGE 7680
#define FORD_LEAD_MIN_RANGE_RATE 8032     // -2.5 m/s
#define FORD_LEAD_MAX_RANGE_RATE 8512
#define FORD_LEAD_STILL_RANGE_RATE 8192U  // 0 m/s range rate (parked lead)
#define FORD_LEAD_MIN_AZIMUTH 7282
#define FORD_LEAD_MAX_AZIMUTH 9106
#define FORD_LEAD_MAX_SPEED 10.5          // m/s (23.5 mph): above this no synthetic lead is replied
#define FORD_LEAD_AMPLITUDE 70U  // 6 dBsm amplitude (70 - 64)

static bool ford_tron_longitudinal = false;  // TRON alpha longitudinal safety variant active
static bool ford_lead_valid = false;         // last Lead_Request (0x540) passed bounds check
static uint32_t ford_lead_range = 0U;        // synthetic lead range (wire steps, 0.015625 m)
static uint32_t ford_lead_range_rate = 0U;   // synthetic lead range rate (wire steps, 0.015625 m/s, offset -128)
static uint32_t ford_lead_azimuth = 0U;      // synthetic lead azimuth (wire steps, 0.0003834 rad, offset -3.1416)
static uint32_t ford_lead_ts = 0U;           // timestamp of last Lead_Request (us)
static bool ford_pca_off = false;            // Pre-Collision Assist switched off (FcwMemStat_B_Actl == 0 in 0x18A)
static uint32_t ford_pca_ts = 0U;            // timestamp of last ACCDATA_3 (0x18A) on bus 2 (us)
static uint32_t ford_speed_ts = 0U;          // timestamp of last BrakeSysFeatures (0x415) speed frame on bus 0 (us)
static bool ford_lead_fallback = false;      // 0x130..0x133 last slot occupied this cycle, so next frame up to 0x134 may carry the lead
static bool ford_acc_off_sent = false;       // TRON camera ACC cancel (0x3E0 0x81F=0) sent; restore allowed once cruise drops
static bool ford_cmbb_latched = false;       // FCW / CMBB (AEB) activity seen: synthetic lead refused until safety mode init

static uint8_t ford_get_counter(const CANPacket_t *msg) {
  uint8_t cnt = 0;
  if (msg->addr == FORD_BrakeSysFeatures) {
    // Signal: VehVActlBrk_No_Cnt
    cnt = (msg->data[2] >> 2) & 0xFU;
  }
  if (msg->addr == FORD_Yaw_Data_FD1) {
    // Signal: VehRollYaw_No_Cnt
    cnt = msg->data[5];
  }
  if (msg->addr == FORD_SteeringPinion_Data) {
    // Signal: StePinAn_No_Cnt (47|4@0+)
    cnt = (msg->data[5] >> 4) & 0xFU;
  }
  return cnt;
}

static uint32_t ford_get_checksum(const CANPacket_t *msg) {
  uint8_t chksum = 0;
  if (msg->addr == FORD_BrakeSysFeatures) {
    // Signal: VehVActlBrk_No_Cs
    chksum = msg->data[3];
  }
  if (msg->addr == FORD_Yaw_Data_FD1) {
    // Signal: VehRollYawW_No_Cs
    chksum = msg->data[4];
  }
  return chksum;
}

static uint32_t ford_compute_checksum(const CANPacket_t *msg) {
  uint8_t chksum = 0;
  if (msg->addr == FORD_BrakeSysFeatures) {
    chksum += msg->data[0] + msg->data[1];  // Veh_V_ActlBrk
    chksum += msg->data[2] >> 6;                    // VehVActlBrk_D_Qf
    chksum += (msg->data[2] >> 2) & 0xFU;           // VehVActlBrk_No_Cnt
    chksum = 0xFFU - chksum;
  }
  if (msg->addr == FORD_Yaw_Data_FD1) {
    chksum += msg->data[0] + msg->data[1];  // VehRol_W_Actl
    chksum += msg->data[2] + msg->data[3];  // VehYaw_W_Actl
    chksum += msg->data[5];                         // VehRollYaw_No_Cnt
    chksum += msg->data[6] >> 6;                    // VehRolWActl_D_Qf
    chksum += (msg->data[6] >> 4) & 0x3U;           // VehYawWActl_D_Qf
    chksum = 0xFFU - chksum;
  }
  return chksum;
}

static bool ford_get_quality_flag_valid(const CANPacket_t *msg) {
  bool valid = false;
  if (msg->addr == FORD_BrakeSysFeatures) {
    valid = (msg->data[2] >> 6) == 0x3U;           // VehVActlBrk_D_Qf
  }
  if (msg->addr == FORD_EngVehicleSpThrottle2) {
    valid = ((msg->data[4] >> 5) & 0x3U) == 0x3U;  // VehVActlEng_D_Qf
  }
  if (msg->addr == FORD_Yaw_Data_FD1) {
    valid = ((msg->data[6] >> 4) & 0x3U) == 0x3U;  // VehYawWActl_D_Qf
  }
  if (msg->addr == FORD_SteeringPinion_Data) {
    valid = ((msg->data[5] >> 2) & 0x3U) == 0x3U;  // StePinCompAnEst_D_Qf (3=OK)
  }
  return valid;
}

#define FORD_INACTIVE_CURVATURE 1000U
#define FORD_INACTIVE_CURVATURE_RATE 4096U
#define FORD_INACTIVE_PATH_OFFSET 512U
#define FORD_INACTIVE_PATH_ANGLE 1000U

#define FORD_CANFD_INACTIVE_CURVATURE_RATE 1024U

static const CurvatureSteeringLimits FORD_STEERING_LIMITS = {
  .max_curvature = 1000,              // 0.02 rad/m * curvature_to_can
  .curvature_to_can = 50000,          // CAN units per rad/m
  .frequency = 20,                    // Hz
  .max_curvature_error = 100,         // 0.002 rad/m * curvature_to_can
  .curvature_error_min_speed = 10.0,  // m/s
  .max_steer_power = 0,               // disabled, Ford has no steed power signal
};

// BluePilot: the Ford 4-signal lateral checks, pinion angle_meas source and angle-mode state
// cppcheck-suppress misra-c2012-20.1; needs the Ford constants defined above
#include "opendbc/bluepilot_lateral/safety/ford.h"

static void ford_rx_hook(const CANPacket_t *msg) {
  // Update in motion state from standstill signal
  if (msg_matches(msg, FORD_DesiredTorqBrk, FORD_MAIN_BUS)) {
    // Signal: VehStop_D_Stat
    vehicle_moving = ((msg->data[3] >> 3) & 0x3U) != 1U;
  }

  // Update vehicle speed
  if (msg_matches(msg, FORD_BrakeSysFeatures, FORD_MAIN_BUS)) {
    // Signal: Veh_V_ActlBrk
    UPDATE_VEHICLE_SPEED(((msg->data[0] << 8) | msg->data[1]) * 0.01 * KPH_TO_MS);
    ford_speed_ts = microsecond_timer_get();
  }

  // Check vehicle speed against a second source
  if (msg_matches(msg, FORD_EngVehicleSpThrottle2, FORD_MAIN_BUS)) {
    // Disable controls if speeds from ABS and PCM ECUs are too far apart.
    // Signal: Veh_V_ActlEng
    float filtered_pcm_speed = ((msg->data[6] << 8) | msg->data[7]) * 0.01 * KPH_TO_MS;
    UPDATE_VEHICLE_SPEED_2(filtered_pcm_speed);
  }

  // Update vehicle yaw rate
  if (msg_matches(msg, FORD_Yaw_Data_FD1, FORD_MAIN_BUS) && !ford_bp_pinion_curvature) {  // BluePilot: pinion source replaces yaw
    // FIXME: safety can receive yaw before new vehicle speed, it should recompute meas on either received
    // Signal: VehYaw_W_Actl
    // TODO: we should use the speed which results in the closest angle measurement to the desired angle
    float ford_yaw_rate = (((msg->data[2] << 8U) | msg->data[3]) * 0.0002) - 6.5;
    float current_curvature = ford_yaw_rate / SAFETY_MAX(vehicle_speed.values[0] / VEHICLE_SPEED_FACTOR, 0.1);
    // convert current curvature into units on CAN for comparison with desired curvature
    update_sample(&curvature_state.meas, ROUND(current_curvature * FORD_STEERING_LIMITS.curvature_to_can));
  }

  ford_bp_rx_hook(msg);  // BluePilot: pinion angle_meas source

  // Update gas pedal
  if (msg_matches(msg, FORD_EngVehicleSpThrottle, FORD_MAIN_BUS)) {
    // Pedal position: (0.1 * val) in percent
    // Signal: ApedPos_Pc_ActlArb
    gas_pressed = (((msg->data[0] & 0x03U) << 8) | msg->data[1]) > 0U;
  }

  // Update brake pedal and cruise state
  if (msg_matches(msg, FORD_EngBrakeData, FORD_MAIN_BUS)) {
    // Signal: BpedDrvAppl_D_Actl
    brake_pressed = ((msg->data[0] >> 4) & 0x3U) == 2U;

    // Signal: CcStat_D_Actl
    unsigned int cruise_state = msg->data[1] & 0x07U;
    bool cruise_engaged = (cruise_state == 4U) || (cruise_state == 5U);
    if (cruise_engaged && !cruise_engaged_prev) {  // new engagement edge: clear any prior 0x3E0 restore permission
      ford_acc_off_sent = false;
    }
    pcm_cruise_check(cruise_engaged);
    acc_main_on = (cruise_state == 3U) || cruise_engaged;
  }

  if (msg_matches(msg, FORD_Steering_Data_FD1, FORD_MAIN_BUS)) {
    mads_button_press = GET_BIT(msg, 40U) ? MADS_BUTTON_PRESSED : MADS_BUTTON_NOT_PRESSED;
  }

  // TRON alpha longitudinal: Pre-Collision Assist state gates synthetic lead replies (0x18A, bus 2, 16 bytes)
  if (msg_matches(msg, FORD_ACCDATA_3, FORD_CAM_BUS, 16U)) {
    // Signal: FcwMemStat_B_Actl (0 is off)
    ford_pca_off = !GET_BIT(msg, 13U);
    ford_pca_ts = microsecond_timer_get();
    // TRON hybrid guard: a Forward Collision Warning output (FcwVisblWarn_B_Rq) or a CMBB post-event flag
    // (CmbbPostEvnt_B_Dsply) extinguishes the synthetic lead until the safety mode initialises again
    if (GET_BIT(msg, 47U) || GET_BIT(msg, 15U)) {
      ford_cmbb_latched = true;
    }
  }

  // TRON hybrid guard: a CMBB (AEB) brake or precharge request on ACCDATA_2 (0x187, bus 2, 16 bytes) latches
  // the synthetic lead off until the safety mode initialises again
  if (msg_matches(msg, FORD_ACCDATA_2, FORD_CAM_BUS, 16U)) {
    // Signals: CmbbBrkDecel_B_Rq (15), CmbbBrkPrchg_D_Rq (55..54)
    if (GET_BIT(msg, 15U) || GET_BIT(msg, 55U) || GET_BIT(msg, 54U)) {
      ford_cmbb_latched = true;
    }
  }
}

// Check synthetic lead bounds in radar wire steps when stored from 0x540 and again before writing a radar reply
static bool ford_lead_in_bounds(uint32_t range, uint32_t range_rate, uint32_t azimuth) {
  const bool range_violation = safety_max_limit_check((int)range, FORD_LEAD_MAX_RANGE, FORD_LEAD_MIN_RANGE);
  const bool range_rate_violation = safety_max_limit_check((int)range_rate, FORD_LEAD_MAX_RANGE_RATE, FORD_LEAD_MIN_RANGE_RATE);
  const bool azimuth_violation = safety_max_limit_check((int)azimuth, FORD_LEAD_MAX_AZIMUTH, FORD_LEAD_MIN_AZIMUTH);
  return !range_violation && !range_rate_violation && !azimuth_violation;
}

static void ford_put_be16(uint8_t *data, uint32_t start, uint32_t value) {
  data[start] = (uint8_t)(value >> 8);
  data[start + 1U] = (uint8_t)(value & 0xFFU);
}

// TRON alpha longitudinal: reply to the front radar's 0x130 (or fallback 0x131..0x134) on bus 1 with the synthetic lead
// placed in the last detection slot (bytes 45..53), only when the slot is empty, PCA is off, and the request is fresh
static bool ford_reply_hook(const CANPacket_t *msg, uint8_t *data) {
  const uint32_t FORD_LEAD_REQUEST_TIMEOUT = 100000U;  // us (100 ms)
  const uint32_t FORD_PCA_TIMEOUT = 250000U;           // us (250 ms; 0x18A arrives every ~43 ms, gaps up to 200 ms)
  const uint32_t FORD_SPEED_TIMEOUT = 250000U;         // us (250 ms; 0x415 arrives at 50 Hz)
  const uint32_t now_us = microsecond_timer_get();

  if (safety_get_ts_elapsed(now_us, ford_lead_ts) > FORD_LEAD_REQUEST_TIMEOUT) {
    ford_lead_valid = false;
  }
  if (safety_get_ts_elapsed(now_us, ford_pca_ts) > FORD_PCA_TIMEOUT) {
    ford_pca_off = false;
  }

  // Signal: CAN_DET_VALID_LEVEL of the last detection slot (bit 0); guard length before reading byte 45
  const bool slot_empty = (GET_LEN(msg) > FORD_LEAD_SLOT) && ((msg->data[FORD_LEAD_SLOT] & 0x1U) == 0U);

  // Put the synthetic lead in the first frame of 0x130..0x134 on bus 1 whose last slot is empty, never more than once per cycle
  const bool in_radar_range = (msg->bus == FORD_RADAR_BUS) && (GET_LEN(msg) == 64U) &&
                              (msg->addr >= FORD_MRR_Detection_017) && (msg->addr <= FORD_MRR_Detection_021);
  const bool frame_017 = in_radar_range && (msg->addr == FORD_MRR_Detection_017);
  const bool radar_frame = frame_017 || (in_radar_range && ford_lead_fallback);
  if (frame_017) {
    ford_lead_fallback = !slot_empty;
  } else if (in_radar_range && ford_lead_fallback) {
    ford_lead_fallback = !slot_empty && (msg->addr < FORD_MRR_Detection_021);
  } else {
    // non-fallback frames leave the cycle fallback state unchanged
  }

  bool send_reply = false;
  // Without controls_allowed, allow only a non-closing (parked) lead; with controls_allowed, keep replying while gas is
  // pressed (the driver's gas pedal overrides stock ACC)
  const bool parked = ford_lead_range_rate >= FORD_LEAD_STILL_RANGE_RATE;
  // TRON hybrid: no synthetic lead above FORD_LEAD_MAX_SPEED, nor after any FCW / CMBB (AEB) activity. The speed
  // sample must also be fresh: it zero-initialises on mode init and holds its last value if 0x415 stalls, so a stale
  // sample would read as standstill and pass the ceiling
  const bool speed_ok = (vehicle_speed.max <= (int)(FORD_LEAD_MAX_SPEED * VEHICLE_SPEED_FACTOR)) &&
                        (safety_get_ts_elapsed(now_us, ford_speed_ts) <= FORD_SPEED_TIMEOUT);
  // fail closed while the rx checks are invalid (lagging / invalid required messages): controls_allowed is already
  // false then, but the parked branch would otherwise still let a synthetic lead out
  const bool lead_allowed = !safety_rx_checks_invalid && (controls_allowed || parked) && ford_tron_longitudinal &&
                            ford_pca_off && ford_lead_valid && slot_empty && speed_ok && !ford_cmbb_latched &&
                            ford_lead_in_bounds(ford_lead_range, ford_lead_range_rate, ford_lead_azimuth);
  if (radar_frame && lead_allowed) {
    send_reply = true;
    data[FORD_LEAD_SLOT] = (uint8_t)((FORD_LEAD_AMPLITUDE << 1) | 1U);     // valid flag + 6 dBsm amplitude
    ford_put_be16(data, FORD_LEAD_SLOT + 1U, ford_lead_range_rate << 2);   // range rate + two flags cleared
    ford_put_be16(data, FORD_LEAD_SLOT + 3U, ford_lead_range << 2);        // range + best azimuth confidence (0)
    ford_put_be16(data, FORD_LEAD_SLOT + 5U, ford_lead_azimuth << 2);      // azimuth + clutter/nd-target flags cleared
    data[FORD_LEAD_SLOT + 7U] = 0U;
    data[FORD_LEAD_SLOT + 8U] &= 0xFEU;
  }
  return send_reply;
}

// TRON camera-side ACC cancel: allow Personality_Data_FD1 (0x3E0, bus 2) feature 0x81F off (0) only while cruise is
// engaged, then restore (1=Adaptive, 2=IACC) only after off was sent and cruise dropped, until next engagement.
// Bytes 0-3 big-endian 0x081F0000/01/02 read little-endian as 0x00001F08/0x01001F08/0x02001F08; byte 4 op=2, bytes 5-7 zero
static bool ford_acc_mode_tx(const CANPacket_t *msg) {
  const uint32_t req = GET_BYTES_LE(msg, 0, 4);  // feature ID (bytes 0-1) and config value (bytes 2-3)
  const bool header_ok = ((msg->data[4] & 0x1FU) == 0x08U) && (GET_BYTES_LE(msg, 5, 3) == 0U);  // op=2 (set), unused bits/bytes zero
  const bool acc_off = header_ok && (req == 0x00001F08U) && cruise_engaged_prev;  // cancel allowed only while cruise engaged
  const bool acc_on = header_ok && ((req == 0x01001F08U) || (req == 0x02001F08U)) &&
                      ford_acc_off_sent && !cruise_engaged_prev;  // restore allowed only after off and cruise dropped
  if (acc_off) {  // remember that openpilot turned 0x81F off so restore is permitted once PCM drops cruise
    ford_acc_off_sent = true;
  }
  return acc_off || acc_on;
}

static bool ford_tx_hook(const CANPacket_t *msg) {
  const LongitudinalLimits FORD_LONG_LIMITS = {
    // acceleration cmd limits (used for brakes)
    // Signal: AccBrkTot_A_Rq
    .max_accel = 5641,       //  1.9999 m/s^s
    .min_accel = 4231,       // -3.4991 m/s^2
    .inactive_accel = 5128,  // -0.0008 m/s^2

    // gas cmd limits
    // Signal: AccPrpl_A_Rq & AccPrpl_A_Pred
    .max_gas = 700,          //  2.0 m/s^2
    .min_gas = 450,          // -0.5 m/s^2
    .inactive_gas = 0,       // -5.0 m/s^2
  };

  bool tx = true;

  // TRON test branch: the 16-byte lane messages carry the DBC payload in bytes 0-7, the rest must be zero
  if ((GET_LEN(msg) == 16U) && (GET_BYTES_64_LE(msg, 8, 8) != 0U)) {
    tx = false;
  }

  // Safety check for ACCDATA accel and brake requests
  if (msg->addr == FORD_ACCDATA) {
    // Signal: AccPrpl_A_Rq
    int gas = ((msg->data[6] & 0x3U) << 8) | msg->data[7];
    // Signal: AccPrpl_A_Pred
    int gas_pred = ((msg->data[2] & 0x3U) << 8) | msg->data[3];
    // Signal: AccBrkTot_A_Rq
    int accel = ((msg->data[0] & 0x1FU) << 8) | msg->data[1];
    // Signal: CmbbDeny_B_Actl
    bool cmbb_deny = (msg->data[4] >> 5) & 1U;

    // Signal: AccBrkPrchg_B_Rq & AccBrkDecel_B_Rq
    bool brake_actuation = (msg->data[6] & 0xC0U) != 0U;

    bool violation = false;
    violation |= longitudinal_accel_checks(accel, FORD_LONG_LIMITS);
    violation |= longitudinal_gas_checks(gas, FORD_LONG_LIMITS);
    violation |= longitudinal_gas_checks(gas_pred, FORD_LONG_LIMITS);

    // Safety check for stock AEB
    violation |= cmbb_deny;  // do not prevent stock AEB actuation

    violation |= !get_longitudinal_allowed() && brake_actuation;

    if (violation) {
      tx = false;
    }
  }

  // TRON alpha longitudinal: store openpilot's synthetic lead request (0x540 on bus 3, never sent on CAN)
  if (msg->addr == FORD_Lead_Request) {
    const uint32_t range = ((uint32_t)msg->data[0] << 8U) | msg->data[1];       // Lead_Range (wire steps, 0.015625 m)
    const uint32_t range_rate = ((uint32_t)msg->data[2] << 8U) | msg->data[3];  // Lead_RangeRate (wire steps)
    const uint32_t azimuth = ((uint32_t)msg->data[4] << 8U) | msg->data[5];     // Lead_Azimuth (wire steps)
    // Bytes 6-7 carry no signals and must stay zero
    const bool unused_violation = (msg->data[6] != 0U) || (msg->data[7] != 0U);

    ford_lead_valid = ford_lead_in_bounds(range, range_rate, azimuth) && !unused_violation;
    ford_lead_range = range;
    ford_lead_range_rate = range_rate;
    ford_lead_azimuth = azimuth;
    ford_lead_ts = microsecond_timer_get();
    if (!ford_lead_valid) {
      tx = false;
    }
  }

  // TRON camera-side ACC cancel/restore on Personality_Data_FD1 (0x3E0, bus 2)
  if (msg->addr == FORD_Personality_Data_FD1) {
    tx = ford_acc_mode_tx(msg);
  }

  // Safety check for Steering_Data_FD1 button signals
  // Note: Many other signals in this message are not relevant to safety (e.g. blinkers, wiper switches, high beam)
  // which we passthru in OP.
  if (msg->addr == FORD_Steering_Data_FD1) {
    // Violation if resume button is pressed while controls not allowed, or
    // if cancel button is pressed when cruise isn't engaged.
    bool violation = false;
    violation |= ((msg->data[1] >> 0) & 1U) && !cruise_engaged_prev;   // Signal: CcAslButtnCnclPress (cancel)
    violation |= ((msg->data[3] >> 1) & 1U) && !controls_allowed;     // Signal: CcAsllButtnResPress (resume)
    // BluePilot (bp-full): ICBM presses Set+/Set-; on ACC that's on but not engaged they engage it, like resume
    violation |= (((msg->data[3] >> 3) & 1U) || ((msg->data[3] >> 4) & 1U)) && !controls_allowed;  // Signals: CcAslButtnSetIncPress, CcAslButtnSetDecPress

    if (violation) {
      tx = false;
    }
  }

  // Safety check for Lane_Assist_Data1 action
  if (msg->addr == FORD_Lane_Assist_Data1) {
    // Do not allow steering using Lane_Assist_Data1 (Lane-Departure Aid).
    // This message must be sent for Lane Centering to work, and can include
    // values such as the steering angle or lane curvature for debugging,
    // but the action (LkaActvStats_D2_Req) must be set to zero.
    unsigned int action = msg->data[0] >> 5;
    if (action != 0U) {
      tx = false;
    }

    ford_bp_lka_tx(msg);  // BluePilot: angle-mode state from the frame's unused bits
  }

  // Safety check for LateralMotionControl action
  if (msg->addr == FORD_LateralMotionControl) {
    // Signal: LatCtl_D_Rq
    bool steer_control_enabled = ((msg->data[4] >> 2) & 0x7U) != 0U;
    unsigned int raw_curvature = (msg->data[0] << 3) | (msg->data[1] >> 5);
    unsigned int raw_curvature_rate = ((msg->data[1] & 0x1FU) << 8) | msg->data[2];
    unsigned int raw_path_angle = (msg->data[3] << 3) | (msg->data[4] >> 5);
    unsigned int raw_path_offset = (msg->data[5] << 2) | (msg->data[6] >> 6);

    bool violation = false;
    if (ford_bp_lateral) {  // BluePilot: 4-signal lateral
      violation = ford_bp_lmc_tx(false, raw_curvature, raw_curvature_rate, raw_path_offset, raw_path_angle, steer_control_enabled);
    } else {
      // These signals are not yet tested with the current safety limits
      violation = (raw_curvature_rate != FORD_INACTIVE_CURVATURE_RATE) || (raw_path_angle != FORD_INACTIVE_PATH_ANGLE) || (raw_path_offset != FORD_INACTIVE_PATH_OFFSET);

      // Check angle error and steer_control_enabled
      int desired_curvature = raw_curvature - FORD_INACTIVE_CURVATURE;  // /FORD_STEERING_LIMITS.curvature_to_can to get real curvature
      violation |= steer_curvature_cmd_checks(desired_curvature, 0, steer_control_enabled, FORD_STEERING_LIMITS);
    }

    if (violation) {
      tx = false;
    }
  }

  // Safety check for LateralMotionControl2 action
  if (msg->addr == FORD_LateralMotionControl2) {
    // Signal: LatCtl_D2_Rq
    bool steer_control_enabled = ((msg->data[0] >> 4) & 0x7U) != 0U;
    unsigned int raw_curvature = (msg->data[2] << 3) | (msg->data[3] >> 5);
    unsigned int raw_curvature_rate = (msg->data[6] << 3) | (msg->data[7] >> 5);
    unsigned int raw_path_angle = ((msg->data[3] & 0x1FU) << 6) | (msg->data[4] >> 2);
    unsigned int raw_path_offset = ((msg->data[4] & 0x3U) << 8) | msg->data[5];

    bool violation = false;
    if (ford_bp_lateral) {  // BluePilot: 4-signal lateral
      violation = ford_bp_lmc_tx(true, raw_curvature, raw_curvature_rate, raw_path_offset, raw_path_angle, steer_control_enabled);
    } else {
      // These signals are not yet tested with the current safety limits
      violation = (raw_curvature_rate != FORD_CANFD_INACTIVE_CURVATURE_RATE) || (raw_path_angle != FORD_INACTIVE_PATH_ANGLE) || (raw_path_offset != FORD_INACTIVE_PATH_OFFSET);

      // Check angle error and steer_control_enabled
      int desired_curvature = raw_curvature - FORD_INACTIVE_CURVATURE;  // /FORD_STEERING_LIMITS.curvature_to_can to get real curvature
      violation |= steer_curvature_cmd_checks(desired_curvature, 0, steer_control_enabled, FORD_STEERING_LIMITS);
    }

    if (violation) {
      tx = false;
    }
  }

  return tx;
}

static safety_config ford_init(uint16_t param) {
  // warning: quality flags are not yet checked in openpilot's CAN parser,
  // this may be the cause of blocked messages
  #define FORD_COMMON_RX_CHECKS \
    {.msg = {{FORD_BrakeSysFeatures, 0, 8, 50U, .max_counter = 15U}, { 0 }, { 0 }}}, \
    /* FORD_EngVehicleSpThrottle2 has a counter that either randomly skips or by 2, likely ECU bug */ \
    /* Some hybrid models also experience a bug where this checksum mismatches for one or two frames under heavy acceleration with ACC */ \
    /* It has been confirmed that the Bronco Sport's camera only disallows ACC for bad quality flags, not counters or checksums, so we match that */ \
    {.msg = {{FORD_EngVehicleSpThrottle2, 0, 8, 50U, .ignore_checksum = true, .ignore_counter = true}, { 0 }, { 0 }}}, \
    {.msg = {{FORD_Yaw_Data_FD1, 0, 8, 100U, .max_counter = 255U}, { 0 }, { 0 }}}, \
    /* These messages have no counter or checksum */ \
    {.msg = {{FORD_EngBrakeData, 0, 8, 10U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}}, \
    {.msg = {{FORD_EngVehicleSpThrottle, 0, 8, 100U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}}, \
    {.msg = {{FORD_DesiredTorqBrk, 0, 8, 50U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}}, \
    {.msg = {{FORD_Steering_Data_FD1, 0, 8, 10U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}}, \

  static RxCheck ford_rx_checks[] = {
    FORD_COMMON_RX_CHECKS
  };

  // BluePilot: enforced only while the pinion angle_meas source is on (ford_bp_init)
  static RxCheck ford_rx_checks_pinion[] = {
    FORD_COMMON_RX_CHECKS
    // StePinAn_No_Cs matches no Ford checksum pattern on real frames: integrity via counter (0-15) + quality flag + 100 Hz
    {.msg = {{FORD_SteeringPinion_Data, 0, 8, 100U, .max_counter = 15U, .ignore_checksum = true}, { 0 }, { 0 }}},
  };

  // TRON test branch: these are 16 bytes with the DBC payload in bytes 0-7; Yaw_Data_FD1, Steering_Data_FD1
  // and SteeringPinion_Data are still 8 bytes
  #define FORD_TRON_RX_CHECKS \
    {.msg = {{FORD_BrakeSysFeatures, 0, 16, 50U, .max_counter = 15U}, { 0 }, { 0 }}}, \
    {.msg = {{FORD_EngVehicleSpThrottle2, 0, 16, 50U, .ignore_checksum = true, .ignore_counter = true}, { 0 }, { 0 }}}, \
    {.msg = {{FORD_Yaw_Data_FD1, 0, 8, 100U, .max_counter = 255U}, { 0 }, { 0 }}}, \
    {.msg = {{FORD_EngBrakeData, 0, 16, 10U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}}, \
    {.msg = {{FORD_EngVehicleSpThrottle, 0, 16, 100U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}}, \
    {.msg = {{FORD_DesiredTorqBrk, 0, 16, 50U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}}, \
    {.msg = {{FORD_Steering_Data_FD1, 0, 8, 10U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}}, \

  static RxCheck ford_tron_rx_checks[] = {
    FORD_TRON_RX_CHECKS
  };

  static RxCheck ford_tron_rx_checks_pinion[] = {
    FORD_TRON_RX_CHECKS
    {.msg = {{FORD_SteeringPinion_Data, 0, 8, 100U, .max_counter = 15U, .ignore_checksum = true}, { 0 }, { 0 }}},
  };

  // TRON alpha longitudinal: ACCDATA_3 (0x18A, bus 2, 16 bytes) gates the synthetic lead on Pre-Collision Assist off.
  // ACCDATA_2 (0x187) is also an rx check: the safety only passes rx-checked frames to the rx hook, so it has to be
  // listed for the CMBB latch to see it (a lagging 0x187 drops controls_allowed, which is fail-closed and fine on
  // the Maverick where 0x187 runs at ~50 Hz)
  #define FORD_TRON_LONG_RX_CHECKS \
    FORD_TRON_RX_CHECKS \
    {.msg = {{FORD_ACCDATA_3, 2, 16, 10U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}}, \
    {.msg = {{FORD_ACCDATA_2, 2, 16, 10U, .ignore_checksum = true, .ignore_counter = true, .ignore_quality_flag = true}, { 0 }, { 0 }}},

  static RxCheck ford_tron_long_rx_checks[] = {
    FORD_TRON_LONG_RX_CHECKS
  };

  static RxCheck ford_tron_long_rx_checks_pinion[] = {
    FORD_TRON_LONG_RX_CHECKS
    {.msg = {{FORD_SteeringPinion_Data, 0, 8, 100U, .max_counter = 15U, .ignore_checksum = true}, { 0 }, { 0 }}},
  };

  // TRON test branch: the lane messages are 16 bytes too, ACCDATA_3 and IPMA_Data stay the camera's;
  // Personality_Data_FD1 on bus 2 cancels ACC via the camera when 0x083 sits on HS2
  static const CanMsg FORD_TRON_TX_MSGS[] = {
    {FORD_Steering_Data_FD1, 0, 8, .check_relay = false},
    {FORD_Steering_Data_FD1, 2, 8, .check_relay = false},
    {FORD_Lane_Assist_Data1, 0, 16, .check_relay = true},
    {FORD_LateralMotionControl2, 0, 16, .check_relay = true},
    {FORD_Personality_Data_FD1, 2, 8, .check_relay = false},
  };

  // TRON alpha longitudinal: adds Lead_Request (0x540) on bus 3 (never transmitted on CAN)
  static const CanMsg FORD_TRON_LONG_TX_MSGS[] = {
    {FORD_Steering_Data_FD1, 0, 8, .check_relay = false},
    {FORD_Steering_Data_FD1, 2, 8, .check_relay = false},
    {FORD_Lane_Assist_Data1, 0, 16, .check_relay = true},
    {FORD_LateralMotionControl2, 0, 16, .check_relay = true},
    {FORD_Personality_Data_FD1, 2, 8, .check_relay = false},
    {FORD_Lead_Request, 3, 8, .check_relay = false},
  };

  #define FORD_COMMON_TX_MSGS \
    {FORD_Steering_Data_FD1, 0, 8, .check_relay = false}, \
    {FORD_Steering_Data_FD1, 2, 8, .check_relay = false}, \
    {FORD_ACCDATA_3, 0, 8, .check_relay = true},          \
    {FORD_Lane_Assist_Data1, 0, 8, .check_relay = true},  \
    {FORD_IPMA_Data, 0, 8, .check_relay = true},          \

#ifdef ALLOW_DEBUG
  static const CanMsg FORD_CANFD_LONG_TX_MSGS[] = {
    FORD_COMMON_TX_MSGS
    {FORD_ACCDATA, 0, 8, .check_relay = true},
    {FORD_LateralMotionControl2, 0, 8, .check_relay = true},
  };
#endif

  static const CanMsg FORD_CANFD_STOCK_TX_MSGS[] = {
    FORD_COMMON_TX_MSGS
    {FORD_LateralMotionControl2, 0, 8, .check_relay = true},
  };

  static const CanMsg FORD_LONG_TX_MSGS[] = {
    FORD_COMMON_TX_MSGS
    {FORD_ACCDATA, 0, 8, .check_relay = true},
    {FORD_LateralMotionControl, 0, 8, .check_relay = true},
  };

  // BluePilot (bp-full): a CAN Ford running the car's own ACC (alpha longitudinal off): no ACCDATA,
  // so the camera's ACCDATA is forwarded to the car
  static const CanMsg FORD_STOCK_TX_MSGS[] = {
    FORD_COMMON_TX_MSGS
    {FORD_LateralMotionControl, 0, 8, .check_relay = true},
  };

  const uint16_t FORD_PARAM_LONGITUDINAL = 1;
  const uint16_t FORD_PARAM_CANFD = 2;
  const bool ford_canfd = GET_FLAG(param, FORD_PARAM_CANFD);
  const uint16_t FORD_PARAM_TRON = 4;  // TRON test branch
  const bool ford_tron = ford_canfd && GET_FLAG(param, FORD_PARAM_TRON);
  ford_tron_longitudinal = false;
  ford_lead_valid = false;
  ford_lead_range = 0U;
  ford_lead_range_rate = 0U;
  ford_lead_azimuth = 0U;
  ford_lead_ts = 0U;
  ford_pca_off = false;
  ford_pca_ts = 0U;
  ford_speed_ts = 0U;
  ford_lead_fallback = false;
  ford_acc_off_sent = false;  // clear any prior 0x3E0 restore permission on mode init
  ford_cmbb_latched = false;  // clear any FCW / CMBB latch on mode init

  safety_config ret;
  if (ford_canfd) {
    ret = BUILD_SAFETY_CFG(ford_rx_checks, FORD_CANFD_STOCK_TX_MSGS);
#ifdef ALLOW_DEBUG
    if (GET_FLAG(param, FORD_PARAM_LONGITUDINAL)) {
      ret = BUILD_SAFETY_CFG(ford_rx_checks, FORD_CANFD_LONG_TX_MSGS);
    }
#endif
    // TRON test branch: outside ALLOW_DEBUG so stock ACC and alpha longitudinal work on any panda build
    if (ford_tron) {
      if (GET_FLAG(param, FORD_PARAM_LONGITUDINAL)) {
        ret = BUILD_SAFETY_CFG(ford_tron_long_rx_checks, FORD_TRON_LONG_TX_MSGS);
        ford_tron_longitudinal = true;
      } else {
        ret = BUILD_SAFETY_CFG(ford_tron_rx_checks, FORD_TRON_TX_MSGS);
      }
    }
  } else {
    // BluePilot (bp-full): BluePilot's own bit, set only when the alpha longitudinal toggle is off;
    // without it a CAN Ford is upstream's (always the longitudinal TX set)
    const uint16_t FORD_PARAM_BP_STOCK_LONG = 0x8000U;
    if (GET_FLAG(param, FORD_PARAM_BP_STOCK_LONG)) {
      ret = BUILD_SAFETY_CFG(ford_rx_checks, FORD_STOCK_TX_MSGS);
    } else {
      ret = BUILD_SAFETY_CFG(ford_rx_checks, FORD_LONG_TX_MSGS);
    }
  }

  // BluePilot: SP safety param (BP lateral, pinion source); the pinion RX check applies only when it is consumed
  if (ford_bp_init(current_safety_param_sp)) {
    if (ford_tron) {
      if (ford_tron_longitudinal) {
        SET_RX_CHECKS(ford_tron_long_rx_checks_pinion, ret);
      } else {
        SET_RX_CHECKS(ford_tron_rx_checks_pinion, ret);  // TRON test branch
      }
    } else {
      SET_RX_CHECKS(ford_rx_checks_pinion, ret);
    }
  }
  return ret;
}

const safety_hooks ford_hooks = {
  .init = ford_init,
  .rx = ford_rx_hook,
  .tx = ford_tx_hook,
  .reply = ford_reply_hook,
  .get_counter = ford_get_counter,
  .get_checksum = ford_get_checksum,
  .compute_checksum = ford_compute_checksum,
  .get_quality_flag_valid = ford_get_quality_flag_valid,
};
