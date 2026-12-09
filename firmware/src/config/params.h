// Persisted parameters (PID gains, trims) — M5 stores this in EEPROM sector.
#pragma once
#include <stdint.h>

#define PARAMS_MAGIC 0x50465243u  // "PFRC"
#define PARAMS_VERSION 1

typedef struct {
    uint32_t magic;
    uint16_t version;
    // rate loops
    float kp_rate, ki_rate, kd_rate;
    // angle loop
    float kp_angle;
    // mahony
    float mah_kp, mah_ki;
    // motor trims (0.1 % units)
    int16_t motor_trim[4];
    // failsafe
    uint16_t fs_hold_ms, fs_disarm_ms;
    uint32_t crc;
} params_t;

extern params_t g_params;
void params_defaults(void);
bool params_load(void);     // false -> defaults applied
bool params_save(void);
