#include "params.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

#ifdef ARDUINO
#include <EEPROM.h>
#else
static uint8_t s_mock_eeprom[sizeof(params_t)];
static bool    s_mock_eeprom_valid = false;
#endif

params_t g_params;

uint32_t params_compute_crc(const params_t *p) {
    if (!p) return 0u;
    // 32-bit FNV-1a over all fields before `crc`
    const uint8_t *bytes = (const uint8_t *)p;
    const size_t len = offsetof(params_t, crc);
    uint32_t hash = 2166136261u;
    for (size_t i = 0; i < len; i++) {
        hash ^= bytes[i];
        hash *= 16777619u;
    }
    return hash;
}

static bool in_range_f(float v, float lo, float hi) {
    return isfinite(v) && v >= lo && v <= hi;
}

static bool params_are_valid(const params_t *p) {
    if (!p) return false;
    if (!in_range_f(p->kp_rate, 0.0f, 500.0f)) return false;
    if (!in_range_f(p->ki_rate, 0.0f, 500.0f)) return false;
    if (!in_range_f(p->kd_rate, 0.0f, 50.0f)) return false;
    if (!in_range_f(p->kp_yaw, 0.0f, 500.0f)) return false;
    if (!in_range_f(p->ki_yaw, 0.0f, 500.0f)) return false;
    if (!in_range_f(p->kp_angle, 0.5f, 20.0f)) return false;
    if (!in_range_f(p->max_angle_deg, 5.0f, 60.0f)) return false;
    if (!in_range_f(p->mah_kp, 0.0f, 10.0f)) return false;
    if (!in_range_f(p->mah_ki, 0.0f, 2.0f)) return false;
    if (!in_range_f(p->gyro_lpf_hz, 10.0f, 500.0f)) return false;
    if (!in_range_f(p->dterm_lpf_hz, 10.0f, 300.0f)) return false;
    if (!in_range_f(p->gyro_notch_hz, 0.0f, 450.0f)) return false;
    if (!in_range_f(p->gyro_notch_bw, 5.0f, 200.0f)) return false;
    if (p->motor_deadband > 150u) return false;
    if (p->safe_throttle_max < 400u || p->safe_throttle_max > 1000u) return false;
    if (p->batt_arm_min_mv < 3000u || p->batt_arm_min_mv > 4200u) return false;
    if (p->batt_warn_mv < 2900u || p->batt_warn_mv > 4100u) return false;
    if (p->batt_crit_mv < 2800u || p->batt_crit_mv > 4000u) return false;
    if (p->adc_scale_mv < 3000u || p->adc_scale_mv > 6000u) return false;
    if (p->fs_hold_ms < 50u || p->fs_hold_ms > 1000u) return false;
    if (p->fs_disarm_ms < 600u || p->fs_disarm_ms > 5000u) return false;

    // Cross-field safety invariants (battery voltage ladder & failsafe timing)
    if (p->batt_crit_mv >= p->batt_warn_mv) return false;
    if (p->batt_warn_mv > p->batt_arm_min_mv) return false;
    if (p->fs_hold_ms >= p->fs_disarm_ms) return false;

    for (int i = 0; i < 4; i++) {
        if (p->motor_trim[i] < -100 || p->motor_trim[i] > 100) return false;
    }
    for (int i = 0; i < 3; i++) {
        if (!isfinite(p->gyro_bias_dps[i]) || !isfinite(p->accel_trim_g[i])) return false;
    }
    return true;
}

void params_defaults(void) {
    memset(&g_params, 0, sizeof(g_params));
    g_params.magic = PARAMS_MAGIC;
    g_params.version = PARAMS_VERSION;
    g_params.wifi_channel = 1;
    g_params.telem_enable = 1;

    // Rate PID defaults (inputs in rad/s, output in mixer units -500..500)
    g_params.kp_rate = 55.0f;
    g_params.ki_rate = 35.0f;
    g_params.kd_rate = 1.2f;

    g_params.kp_yaw = 80.0f;
    g_params.ki_yaw = 25.0f;

    // Outer angle P loop (rad -> rad/s) & max bank limit
    g_params.kp_angle = 4.5f;
    g_params.max_angle_deg = 30.0f;

    // Mahony 6-DOF fusion gains
    g_params.mah_kp = 0.6f;
    g_params.mah_ki = 0.02f;

    // Filtering (Hz)
    g_params.gyro_lpf_hz = 80.0f;
    g_params.dterm_lpf_hz = 45.0f;
    g_params.gyro_notch_hz = 180.0f;
    g_params.gyro_notch_bw = 40.0f;

    // Coreless motor deadband & SAFE mode throttle limit
    g_params.motor_deadband = 55;
    g_params.safe_throttle_max = 880;

    // 1S LiPo thresholds (mV)
    g_params.batt_arm_min_mv = 3500;
    g_params.batt_warn_mv = 3400;
    g_params.batt_crit_mv = 3200;
    g_params.adc_scale_mv = 4200;

    // Failsafe timings (ms)
    g_params.fs_hold_ms = 200;
    g_params.fs_disarm_ms = 1500;

    // Default broadcast/placeholder peer MAC (FF:FF:FF:FF:FF:FF accepts any TX)
    memset(g_params.ground_mac, 0xFF, sizeof(g_params.ground_mac));

    g_params.crc = params_compute_crc(&g_params);
}

bool params_load(void) {
    params_defaults();
    params_t stored;
#ifdef ARDUINO
    EEPROM.begin(sizeof(params_t));
    EEPROM.get(0, stored);
#else
    if (!s_mock_eeprom_valid) return false;
    memcpy(&stored, s_mock_eeprom, sizeof(params_t));
#endif
    if (stored.magic != PARAMS_MAGIC || stored.version != PARAMS_VERSION) {
        return false;
    }
    if (stored.crc != params_compute_crc(&stored)) {
        return false;
    }
    if (!params_are_valid(&stored)) {
        return false;
    }
    g_params = stored;
    return true;
}

bool params_save(void) {
    if (!params_are_valid(&g_params)) {
        return false;
    }
    g_params.magic = PARAMS_MAGIC;
    g_params.version = PARAMS_VERSION;
    g_params.crc = params_compute_crc(&g_params);
#ifdef ARDUINO
    EEPROM.begin(sizeof(params_t));
    EEPROM.put(0, g_params);
    return EEPROM.commit();
#else
    memcpy(s_mock_eeprom, &g_params, sizeof(params_t));
    s_mock_eeprom_valid = true;
    return true;
#endif
}

static bool clamp_check(float v, float lo, float hi, float *out) {
    if (isnan(v) || isinf(v) || v < lo || v > hi) return false;
    *out = v;
    return true;
}

bool params_get_by_id(uint8_t id, float *out_val) {
    if (!out_val) return false;
    switch ((mpfc_param_id_t)id) {
        case PARAM_KP_RATE:           *out_val = g_params.kp_rate; return true;
        case PARAM_KI_RATE:           *out_val = g_params.ki_rate; return true;
        case PARAM_KD_RATE:           *out_val = g_params.kd_rate; return true;
        case PARAM_KP_YAW:            *out_val = g_params.kp_yaw; return true;
        case PARAM_KI_YAW:            *out_val = g_params.ki_yaw; return true;
        case PARAM_KP_ANGLE:          *out_val = g_params.kp_angle; return true;
        case PARAM_MAX_ANGLE_DEG:     *out_val = g_params.max_angle_deg; return true;
        case PARAM_MAH_KP:            *out_val = g_params.mah_kp; return true;
        case PARAM_MAH_KI:            *out_val = g_params.mah_ki; return true;
        case PARAM_GYRO_LPF_HZ:       *out_val = g_params.gyro_lpf_hz; return true;
        case PARAM_DTERM_LPF_HZ:      *out_val = g_params.dterm_lpf_hz; return true;
        case PARAM_GYRO_NOTCH_HZ:     *out_val = g_params.gyro_notch_hz; return true;
        case PARAM_GYRO_NOTCH_BW:     *out_val = g_params.gyro_notch_bw; return true;
        case PARAM_MOTOR_DEADBAND:    *out_val = (float)g_params.motor_deadband; return true;
        case PARAM_SAFE_THROTTLE_MAX: *out_val = (float)g_params.safe_throttle_max; return true;
        case PARAM_BATT_ARM_MIN_MV:   *out_val = (float)g_params.batt_arm_min_mv; return true;
        case PARAM_BATT_WARN_MV:      *out_val = (float)g_params.batt_warn_mv; return true;
        case PARAM_BATT_CRIT_MV:      *out_val = (float)g_params.batt_crit_mv; return true;
        case PARAM_ADC_SCALE_MV:      *out_val = (float)g_params.adc_scale_mv; return true;
        case PARAM_FS_HOLD_MS:        *out_val = (float)g_params.fs_hold_ms; return true;
        case PARAM_FS_DISARM_MS:      *out_val = (float)g_params.fs_disarm_ms; return true;
        case PARAM_TRIM_M1:           *out_val = (float)g_params.motor_trim[0]; return true;
        case PARAM_TRIM_M2:           *out_val = (float)g_params.motor_trim[1]; return true;
        case PARAM_TRIM_M3:           *out_val = (float)g_params.motor_trim[2]; return true;
        case PARAM_TRIM_M4:           *out_val = (float)g_params.motor_trim[3]; return true;
        default:                      return false;
    }
}

bool params_set_by_id(uint8_t id, float val) {
    float v = 0.0f;
    switch ((mpfc_param_id_t)id) {
        case PARAM_KP_RATE:
            if (!clamp_check(val, 0.0f, 500.0f, &v)) return false;
            g_params.kp_rate = v; return true;
        case PARAM_KI_RATE:
            if (!clamp_check(val, 0.0f, 500.0f, &v)) return false;
            g_params.ki_rate = v; return true;
        case PARAM_KD_RATE:
            if (!clamp_check(val, 0.0f, 50.0f, &v)) return false;
            g_params.kd_rate = v; return true;
        case PARAM_KP_YAW:
            if (!clamp_check(val, 0.0f, 500.0f, &v)) return false;
            g_params.kp_yaw = v; return true;
        case PARAM_KI_YAW:
            if (!clamp_check(val, 0.0f, 500.0f, &v)) return false;
            g_params.ki_yaw = v; return true;
        case PARAM_KP_ANGLE:
            if (!clamp_check(val, 0.5f, 20.0f, &v)) return false;
            g_params.kp_angle = v; return true;
        case PARAM_MAX_ANGLE_DEG:
            if (!clamp_check(val, 5.0f, 60.0f, &v)) return false;
            g_params.max_angle_deg = v; return true;
        case PARAM_MAH_KP:
            if (!clamp_check(val, 0.0f, 10.0f, &v)) return false;
            g_params.mah_kp = v; return true;
        case PARAM_MAH_KI:
            if (!clamp_check(val, 0.0f, 2.0f, &v)) return false;
            g_params.mah_ki = v; return true;
        case PARAM_GYRO_LPF_HZ:
            if (!clamp_check(val, 10.0f, 500.0f, &v)) return false;
            g_params.gyro_lpf_hz = v; return true;
        case PARAM_DTERM_LPF_HZ:
            if (!clamp_check(val, 10.0f, 300.0f, &v)) return false;
            g_params.dterm_lpf_hz = v; return true;
        case PARAM_GYRO_NOTCH_HZ:
            if (!clamp_check(val, 0.0f, 450.0f, &v)) return false;
            g_params.gyro_notch_hz = v; return true;
        case PARAM_GYRO_NOTCH_BW:
            if (!clamp_check(val, 5.0f, 200.0f, &v)) return false;
            g_params.gyro_notch_bw = v; return true;
        case PARAM_MOTOR_DEADBAND:
            if (!clamp_check(val, 0.0f, 150.0f, &v)) return false;
            g_params.motor_deadband = (uint16_t)v; return true;
        case PARAM_SAFE_THROTTLE_MAX:
            if (!clamp_check(val, 400.0f, 1000.0f, &v)) return false;
            g_params.safe_throttle_max = (uint16_t)v; return true;
        case PARAM_BATT_ARM_MIN_MV:
            if (!clamp_check(val, 3000.0f, 4200.0f, &v)) return false;
            if ((uint16_t)v < g_params.batt_warn_mv) return false;
            g_params.batt_arm_min_mv = (uint16_t)v; return true;
        case PARAM_BATT_WARN_MV:
            if (!clamp_check(val, 2900.0f, 4100.0f, &v)) return false;
            if ((uint16_t)v <= g_params.batt_crit_mv ||
                (uint16_t)v > g_params.batt_arm_min_mv) return false;
            g_params.batt_warn_mv = (uint16_t)v; return true;
        case PARAM_BATT_CRIT_MV:
            if (!clamp_check(val, 2800.0f, 4000.0f, &v)) return false;
            if ((uint16_t)v >= g_params.batt_warn_mv) return false;
            g_params.batt_crit_mv = (uint16_t)v; return true;
        case PARAM_ADC_SCALE_MV:
            if (!clamp_check(val, 3000.0f, 6000.0f, &v)) return false;
            g_params.adc_scale_mv = (uint16_t)v; return true;
        case PARAM_FS_HOLD_MS:
            if (!clamp_check(val, 50.0f, 1000.0f, &v)) return false;
            if ((uint16_t)v >= g_params.fs_disarm_ms) return false;
            g_params.fs_hold_ms = (uint16_t)v; return true;
        case PARAM_FS_DISARM_MS:
            if (!clamp_check(val, 600.0f, 5000.0f, &v)) return false;
            if ((uint16_t)v <= g_params.fs_hold_ms) return false;
            g_params.fs_disarm_ms = (uint16_t)v; return true;
        case PARAM_TRIM_M1:
        case PARAM_TRIM_M2:
        case PARAM_TRIM_M3:
        case PARAM_TRIM_M4:
            if (!clamp_check(val, -100.0f, 100.0f, &v)) return false;
            g_params.motor_trim[id - PARAM_TRIM_M1] = (int16_t)v;
            return true;
        default:
            return false;
    }
}
