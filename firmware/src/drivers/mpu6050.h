// MPU6050 driver: raw 1 kHz reads, self-calibration, bus recovery.
#pragma once
#include <stdint.h>
#include <stdbool.h>

typedef struct {
    int16_t gx, gy, gz;   // raw
    int16_t ax, ay, az;
    float   bias_gx, bias_gy, bias_gz; // dps after cal
    bool    ok;
    uint32_t last_ok_ms;
} mpu_t;

bool mpu_init(void);
// Non-blocking-ish read of latest sample (blocking wire time ~0.4 ms @400 kHz).
bool mpu_read(mpu_t *out);
// Average N samples while board must be motionless. Returns false if moved.
bool mpu_calibrate(uint16_t samples);
// Pulse SCL 9x to release a stuck slave (motor-noise risk, plan §5/M5).
void mpu_bus_recover(void);
