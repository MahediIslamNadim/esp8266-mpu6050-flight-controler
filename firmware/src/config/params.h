// Persisted parameters (PID gains, filters, motor trims, failsafe, battery)
// Stored in flash-backed EEPROM sector with versioned magic + FNV-1a CRC32.
#pragma once

#include <stdbool.h>
#include <stdint.h>

#define PARAMS_MAGIC   0x50465243u  // "PFRC"
#define PARAMS_VERSION 2u

typedef enum {
    PARAM_KP_RATE = 0,
    PARAM_KI_RATE = 1,
    PARAM_KD_RATE = 2,
    PARAM_KP_YAW  = 3,
    PARAM_KI_YAW  = 4,
    PARAM_KP_ANGLE = 5,
    PARAM_MAX_ANGLE_DEG = 6,
    PARAM_MAH_KP = 7,
    PARAM_MAH_KI = 8,
    PARAM_GYRO_LPF_HZ = 9,
    PARAM_DTERM_LPF_HZ = 10,
    PARAM_GYRO_NOTCH_HZ = 11,
    PARAM_GYRO_NOTCH_BW = 12,
    PARAM_MOTOR_DEADBAND = 13,
    PARAM_SAFE_THROTTLE_MAX = 14,
    PARAM_BATT_ARM_MIN_MV = 15,
    PARAM_BATT_WARN_MV = 16,
    PARAM_BATT_CRIT_MV = 17,
    PARAM_ADC_SCALE_MV = 18,
    PARAM_FS_HOLD_MS = 19,
    PARAM_FS_DISARM_MS = 20,
    PARAM_TRIM_M1 = 21,
    PARAM_TRIM_M2 = 22,
    PARAM_TRIM_M3 = 23,
    PARAM_TRIM_M4 = 24,
    PARAM_COUNT
} mpfc_param_id_t;

typedef struct {
    uint32_t magic;
    uint16_t version;
    uint8_t  wifi_channel;
    uint8_t  telem_enable;

    // Roll & pitch inner rate PID
    float kp_rate;
    float ki_rate;
    float kd_rate;

    // Yaw inner rate PI
    float kp_yaw;
    float ki_yaw;

    // Outer angle P loop & max bank angle (deg)
    float kp_angle;
    float max_angle_deg;

    // Mahony attitude estimator gains
    float mah_kp;
    float mah_ki;

    // Gyro & D-term filtering
    float gyro_lpf_hz;
    float dterm_lpf_hz;
    float gyro_notch_hz;   // 0 disables notch
    float gyro_notch_bw;

    // Coreless motor calibration
    uint16_t motor_deadband;     // 0..150 (duty out of 1000 for static friction)
    uint16_t safe_throttle_max;  // 500..1000 cap in SAFE/LAUNCH mode
    int16_t  motor_trim[4];      // -100..+100 (0.1% duty units)

    // Persisted IMU bias offsets
    float gyro_bias_dps[3];
    float accel_trim_g[3];

    // 1S LiPo voltage thresholds (mV)
    uint16_t batt_arm_min_mv;
    uint16_t batt_warn_mv;
    uint16_t batt_crit_mv;
    uint16_t adc_scale_mv;       // Full-scale mV at ADC=1023

    // Failsafe ladder timings (ms)
    uint16_t fs_hold_ms;
    uint16_t fs_disarm_ms;

    // Peer ground controller MAC address
    uint8_t ground_mac[6];
    uint16_t reserved;

    // Checksum over all preceding fields
    uint32_t crc;
} params_t;

extern params_t g_params;

uint32_t params_compute_crc(const params_t *p);
void     params_defaults(void);
bool     params_load(void);   // false -> defaults applied
bool     params_save(void);

bool     params_get_by_id(uint8_t id, float *out_val);
bool     params_set_by_id(uint8_t id, float val);
