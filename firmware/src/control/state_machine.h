// Arming safety checks & Betaflight-style failsafe ladder (FIRMWARE_PLAN M3).
#pragma once

#include <stdbool.h>
#include <stdint.h>

typedef enum {
    ST_DISARMED = 0,
    ST_ARMED    = 1,
    ST_FAILSAFE = 2
} fc_state_t;

// Bitmask of reasons blocking arming (0 = ready to arm)
typedef enum {
    ARM_OK             = 0,
    ARM_NO_LINK        = (1u << 0),
    ARM_THROTTLE_HIGH  = (1u << 1),
    ARM_NOT_LEVEL      = (1u << 2),
    ARM_GYRO_MOVING    = (1u << 3),
    ARM_LOW_BATT       = (1u << 4),
    ARM_IMU_FAULT      = (1u << 5),
    ARM_SWITCH_LATCHED = (1u << 6),
    ARM_CAL_REQUIRED   = (1u << 7)
} arm_block_flags_t;

#define FS_DEFAULT_HOLD_MS   200u
#define FS_DEFAULT_LEVEL_MS  500u
#define FS_DEFAULT_DISARM_MS 1500u
#define ARM_MAX_THROTTLE_CH  260u   // Stick must be in bottom ~4% of 200..1800
#define ARM_MAX_TILT_DEG     15.0f
#define ARM_MAX_GYRO_DPS     25.0f

typedef struct {
    bool     link_ok;
    bool     imu_ok;
    bool     imu_calibrated;        // Fresh, successful motionless gyro calibration
    bool     arm_switch;
    uint16_t throttle_ch;      // 200..1800
    float    abs_roll_deg;
    float    abs_pitch_deg;
    float    gyro_norm_dps;
    uint16_t batt_mv;
    uint16_t batt_arm_min_mv;
} sm_inputs_t;

typedef struct {
    fc_state_t state;
    uint32_t   last_link_ms;
    uint32_t   failsafe_enter_ms;
    uint16_t   last_good_throttle;  // 0..1000 mixer scale
    uint16_t   fs_level_ms;
    uint16_t   fs_disarm_ms;
    uint8_t    arm_block_flags;
    bool       saw_switch_off;      // Rising-edge safety latch
} fc_sm_t;

void       sm_init(fc_sm_t *s, uint16_t fs_level_ms = FS_DEFAULT_LEVEL_MS,
                   uint16_t fs_disarm_ms = FS_DEFAULT_DISARM_MS);
void       sm_on_link_packet(fc_sm_t *s, uint32_t now_ms);
void       sm_force_disarm(fc_sm_t *s);
uint8_t    sm_eval_arm_checks(const fc_sm_t *s, const sm_inputs_t *in);
bool       sm_arm_checks_ok(bool link_ok, bool gyro_calm, bool level, bool batt_ok);
fc_state_t sm_update(fc_sm_t *s, uint32_t now_ms, const sm_inputs_t *in,
                     uint16_t current_throttle_0_1000);

// Computes controlled failsafe descent throttle (0..1000) while in ST_FAILSAFE.
uint16_t   sm_failsafe_throttle(const fc_sm_t *s, uint32_t now_ms);
