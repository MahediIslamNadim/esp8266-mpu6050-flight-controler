#include "mpu6050.h"
#include <Arduino.h>
#include <Wire.h>

// Register map (MPU-6000/6050 datasheet, Product Spec PS-MPU-6000A-00)
#define MPU_ADDR        0x68
#define REG_WHO_AM_I    0x75
#define REG_PWR_MGMT_1  0x6B
#define REG_SMPLRT_DIV  0x19
#define REG_CONFIG      0x1A
#define REG_GYRO_CFG    0x1B
#define REG_ACCEL_CFG   0x1C
#define REG_ACCEL_XOUT  0x3B
#define REG_GYRO_XOUT   0x43

#define GFS_2000DPS 0x03
#define AFS_8G      0x02
#define DLPF_42HZ   0x03

static mpu_t mpu;

// WHO_AM_I on clones returns 0x98/0x12 etc. — never hard-fail on it (plan §1.2).
static bool reg_write(uint8_t reg, uint8_t val) {
    Wire.beginTransmission(MPU_ADDR);
    Wire.write(reg);
    Wire.write(val);
    return Wire.endTransmission() == 0;
}

static bool reg_read(uint8_t reg, uint8_t *buf, uint8_t n) {
    Wire.beginTransmission(MPU_ADDR);
    Wire.write(reg);
    if (Wire.endTransmission(false) != 0) return false;
    if (Wire.requestFrom((int)MPU_ADDR, (int)n) != n) return false;
    for (uint8_t i = 0; i < n; i++) buf[i] = Wire.read();
    return true;
}

bool mpu_init(void) {
    Wire.begin(4, 5);          // SDA GPIO4, SCL GPIO5
    Wire.setClock(400000);
    mpu.ok = false;
    if (!reg_write(REG_PWR_MGMT_1, 0x80)) { mpu_bus_recover(); return false; }
    delay(100);
    reg_write(REG_PWR_MGMT_1, 0x01);      // clock = PLL gyro X
    reg_write(REG_GYRO_CFG,  GFS_2000DPS);
    reg_write(REG_ACCEL_CFG, AFS_8G);
    reg_write(REG_CONFIG,    DLPF_42HZ);
    reg_write(REG_SMPLRT_DIV, 0x00);      // 1 kHz
    uint8_t id = 0;
    reg_read(REG_WHO_AM_I, &id, 1);
    mpu.ok = (id == 0x68 || id == 0x98 || id == 0x12 || id == 0x00);
    mpu.last_ok_ms = millis();
    return mpu.ok;
}

bool mpu_read(mpu_t *out) {
    uint8_t b[14];
    if (!reg_read(REG_ACCEL_XOUT, b, 14)) { mpu.ok = false; return false; }
    mpu.ax = (b[0] << 8) | b[1];
    mpu.ay = (b[2] << 8) | b[3];
    mpu.az = (b[4] << 8) | b[5];
    mpu.gx = (b[8] << 8) | b[9];
    mpu.gy = (b[10] << 8) | b[11];
    mpu.gz = (b[12] << 8) | b[13];
    mpu.ok = true;
    mpu.last_ok_ms = millis();
    *out = mpu;
    return true;
}

bool mpu_calibrate(uint16_t samples) {
    double sx = 0, sy = 0, sz = 0;
    for (uint16_t i = 0; i < samples; i++) {
        mpu_t s;
        if (!mpu_read(&s)) return false;
        sx += s.gx; sy += s.gy; sz += s.gz;
        delay(1);
    }
    // 2000 dps -> 16.4 LSB per dps
    mpu.bias_gx = sx / samples / 16.4f;
    mpu.bias_gy = sy / samples / 16.4f;
    mpu.bias_gz = sz / samples / 16.4f;
    return fabs(mpu.bias_gx) < 5 && fabs(mpu.bias_gy) < 5 && fabs(mpu.bias_gz) < 5;
}

void mpu_bus_recover(void) {
    // Toggle SCL up to 9 times so a half-transacted slave releases SDA.
    pinMode(5, OUTPUT);
    for (int i = 0; i < 9; i++) { digitalWrite(5, LOW); delayMicroseconds(5); digitalWrite(5, HIGH); delayMicroseconds(5); }
    Wire.begin(4, 5);
    Wire.setClock(400000);
}
