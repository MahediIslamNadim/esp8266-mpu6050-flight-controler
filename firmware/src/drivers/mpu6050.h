// MPU6050 I2C IMU driver: 1 kHz raw burst read, motion-checked gyro calibration,
// clone-tolerant probing with register readback, and 9-clock I2C bus recovery.
#pragma once

#include <stdbool.h>
#include <stdint.h>

#define MPU_GYRO_LSB_PER_DPS  16.4f    // +/-2000 dps full-scale
#define MPU_ACCEL_LSB_PER_G   4096.0f  // +/-8g full-scale

typedef struct {
    int16_t  ax, ay, az;           // Raw 16-bit accelerometer
    int16_t  gx, gy, gz;           // Raw 16-bit gyroscope
    int16_t  temp_raw;             // Raw die temperature
    float    temp_c;               // Die temperature (deg C)
    float    bias_gx, bias_gy, bias_gz;  // Calibrated gyro bias (dps)
    float    trim_ax, trim_ay, trim_az;  // Optional accel trim (g)
    uint8_t  who_am_i;
    bool     ok;
    uint32_t last_ok_ms;
    uint32_t i2c_errors;
} mpu_t;

bool mpu_init(int sda_pin = 4, int scl_pin = 5);
bool mpu_read(mpu_t *out);
bool mpu_calibrate(uint16_t samples);
void mpu_set_bias(float bx_dps, float by_dps, float bz_dps);
void mpu_get_bias(float out_bias_dps[3]);
void mpu_scale_dps_g(const mpu_t *s, float gyro_dps[3], float accel_g[3]);
void mpu_bus_recover(void);
