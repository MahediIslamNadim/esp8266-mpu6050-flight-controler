#include "mpu6050.h"

#include <Arduino.h>
#include <Wire.h>
#include <math.h>
#include <string.h>

// MPU-6000/6050 Register Map (RM-MPU-6000A-00)
static const uint8_t MPU_ADDR   = 0x68u;
#define REG_SMPLRT_DIV   0x19u
#define REG_CONFIG       0x1Au
#define REG_GYRO_CFG     0x1Bu
#define REG_ACCEL_CFG    0x1Cu
#define REG_ACCEL_XOUT_H 0x3Bu
#define REG_PWR_MGMT_1   0x6Bu
#define REG_WHO_AM_I     0x75u

// FS_SEL and AFS_SEL occupy bits [4:3] of registers 0x1B and 0x1C
#define GFS_2000DPS_BITS (0x03u << 3)  // 0x18 -> +/-2000 dps (16.4 LSB/dps)
#define AFS_8G_BITS      (0x02u << 3)  // 0x10 -> +/-8g       (4096 LSB/g)
#define DLPF_42HZ_BITS   0x03u         // 42 Hz hardware DLPF, 1 kHz internal rate

static mpu_t s_mpu;
static int   s_sda = 4;
static int   s_scl = 5;

static bool reg_write(uint8_t reg, uint8_t val) {
    Wire.beginTransmission(MPU_ADDR);
    Wire.write(reg);
    Wire.write(val);
    return Wire.endTransmission(true) == 0;
}

static bool reg_read(uint8_t reg, uint8_t *buf, uint8_t len) {
    Wire.beginTransmission(MPU_ADDR);
    Wire.write(reg);
    if (Wire.endTransmission(false) != 0) return false;
    uint8_t got = (uint8_t)Wire.requestFrom((uint8_t)MPU_ADDR, len, (uint8_t)true);
    if (got != len) return false;
    for (uint8_t i = 0; i < len; i++) {
        buf[i] = (uint8_t)Wire.read();
    }
    return true;
}

static bool configure_registers(void) {
    if (!reg_write(REG_PWR_MGMT_1, 0x01u)) return false;   // Wake, PLL with X-axis gyro
    if (!reg_write(REG_CONFIG,     DLPF_42HZ_BITS)) return false;
    if (!reg_write(REG_SMPLRT_DIV, 0x00u)) return false;   // 1 kHz output rate
    if (!reg_write(REG_GYRO_CFG,   GFS_2000DPS_BITS)) return false;
    if (!reg_write(REG_ACCEL_CFG,  AFS_8G_BITS)) return false;

    // Readback verification rejects floating/shorted I2C buses even on MPU clones
    uint8_t gcfg = 0, acfg = 0;
    if (!reg_read(REG_GYRO_CFG, &gcfg, 1)) return false;
    if (!reg_read(REG_ACCEL_CFG, &acfg, 1)) return false;
    return ((gcfg & 0x18u) == GFS_2000DPS_BITS) &&
           ((acfg & 0x18u) == AFS_8G_BITS);
}

bool mpu_init(int sda_pin, int scl_pin) {
    s_sda = sda_pin;
    s_scl = scl_pin;
    float saved_bias[3] = {s_mpu.bias_gx, s_mpu.bias_gy, s_mpu.bias_gz};
    memset(&s_mpu, 0, sizeof(s_mpu));
    s_mpu.bias_gx = saved_bias[0];
    s_mpu.bias_gy = saved_bias[1];
    s_mpu.bias_gz = saved_bias[2];

    Wire.begin(s_sda, s_scl);
    Wire.setClock(400000u);

    // Device reset
    if (!reg_write(REG_PWR_MGMT_1, 0x80u)) {
        mpu_bus_recover();
        if (!reg_write(REG_PWR_MGMT_1, 0x80u)) return false;
    }
    delay(60);

    uint8_t id = 0xFFu;
    if (!reg_read(REG_WHO_AM_I, &id, 1)) return false;
    s_mpu.who_am_i = id;
    // Reject all-zeros / all-ones stuck bus; accept genuine 0x68/0x70 and common clones
    if (id == 0x00u || id == 0xFFu) return false;

    if (!configure_registers()) return false;

    s_mpu.ok = true;
    s_mpu.last_ok_ms = millis();
    return true;
}

bool mpu_read(mpu_t *out) {
    uint8_t b[14];
    if (!reg_read(REG_ACCEL_XOUT_H, b, sizeof(b))) {
        s_mpu.ok = false;
        s_mpu.i2c_errors++;
        return false;
    }
    s_mpu.ax       = (int16_t)((uint16_t)(b[0]  << 8) | b[1]);
    s_mpu.ay       = (int16_t)((uint16_t)(b[2]  << 8) | b[3]);
    s_mpu.az       = (int16_t)((uint16_t)(b[4]  << 8) | b[5]);
    s_mpu.temp_raw = (int16_t)((uint16_t)(b[6]  << 8) | b[7]);
    s_mpu.gx       = (int16_t)((uint16_t)(b[8]  << 8) | b[9]);
    s_mpu.gy       = (int16_t)((uint16_t)(b[10] << 8) | b[11]);
    s_mpu.gz       = (int16_t)((uint16_t)(b[12] << 8) | b[13]);
    s_mpu.temp_c   = (float)s_mpu.temp_raw / 340.0f + 36.53f;
    s_mpu.ok       = true;
    s_mpu.last_ok_ms = millis();

    if (out) *out = s_mpu;
    return true;
}

bool mpu_calibrate(uint16_t samples) {
    if (samples == 0) return false;
    double sx = 0.0, sy = 0.0, sz = 0.0;
    int16_t min_g[3] = { 32767,  32767,  32767};
    int16_t max_g[3] = {-32768, -32768, -32768};

    for (uint16_t i = 0; i < samples; i++) {
        mpu_t s;
        if (!mpu_read(&s)) return false;
        sx += s.gx;
        sy += s.gy;
        sz += s.gz;

        int16_t g_raw[3] = {s.gx, s.gy, s.gz};
        for (int a = 0; a < 3; a++) {
            if (g_raw[a] < min_g[a]) min_g[a] = g_raw[a];
            if (g_raw[a] > max_g[a]) max_g[a] = g_raw[a];
        }

        delayMicroseconds(1000);
        if ((i & 0x0Fu) == 0u) yield();  // Keep ESP8266 WiFi & soft WDT fed
    }

    // Reject calibration if the frame was bumped (>35 dps peak-to-peak excursion)
    for (int a = 0; a < 3; a++) {
        float span_dps = (float)((int32_t)max_g[a] - (int32_t)min_g[a]) / MPU_GYRO_LSB_PER_DPS;
        if (span_dps > 35.0f) return false;
    }

    float bx = (float)(sx / (double)samples) / MPU_GYRO_LSB_PER_DPS;
    float by = (float)(sy / (double)samples) / MPU_GYRO_LSB_PER_DPS;
    float bz = (float)(sz / (double)samples) / MPU_GYRO_LSB_PER_DPS;

    // Sanity check against damaged MEMS element (>15 dps static offset)
    if (fabsf(bx) > 15.0f || fabsf(by) > 15.0f || fabsf(bz) > 15.0f) {
        return false;
    }

    s_mpu.bias_gx = bx;
    s_mpu.bias_gy = by;
    s_mpu.bias_gz = bz;
    return true;
}

void mpu_set_bias(float bx_dps, float by_dps, float bz_dps) {
    s_mpu.bias_gx = bx_dps;
    s_mpu.bias_gy = by_dps;
    s_mpu.bias_gz = bz_dps;
}

void mpu_get_bias(float out_bias_dps[3]) {
    if (!out_bias_dps) return;
    out_bias_dps[0] = s_mpu.bias_gx;
    out_bias_dps[1] = s_mpu.bias_gy;
    out_bias_dps[2] = s_mpu.bias_gz;
}

void mpu_scale_dps_g(const mpu_t *s, float gyro_dps[3], float accel_g[3]) {
    if (!s) return;
    if (gyro_dps) {
        gyro_dps[0] = (float)s->gx / MPU_GYRO_LSB_PER_DPS - s_mpu.bias_gx;
        gyro_dps[1] = (float)s->gy / MPU_GYRO_LSB_PER_DPS - s_mpu.bias_gy;
        gyro_dps[2] = (float)s->gz / MPU_GYRO_LSB_PER_DPS - s_mpu.bias_gz;
    }
    if (accel_g) {
        accel_g[0] = (float)s->ax / MPU_ACCEL_LSB_PER_G - s_mpu.trim_ax;
        accel_g[1] = (float)s->ay / MPU_ACCEL_LSB_PER_G - s_mpu.trim_ay;
        accel_g[2] = (float)s->az / MPU_ACCEL_LSB_PER_G - s_mpu.trim_az;
    }
}

void mpu_bus_recover(void) {
    // Release stuck I2C slave by pulsing SCL up to 9 clocks until SDA goes HIGH,
    // followed by an explicit STOP condition (SDA LOW -> HIGH while SCL HIGH).
    pinMode(s_sda, INPUT_PULLUP);
    pinMode(s_scl, OUTPUT);
    digitalWrite(s_scl, HIGH);
    delayMicroseconds(5);

    for (int i = 0; i < 9 && digitalRead(s_sda) == LOW; i++) {
        digitalWrite(s_scl, LOW);
        delayMicroseconds(5);
        digitalWrite(s_scl, HIGH);
        delayMicroseconds(5);
    }

    // Generate STOP condition
    pinMode(s_sda, OUTPUT);
    digitalWrite(s_sda, LOW);
    delayMicroseconds(5);
    digitalWrite(s_scl, HIGH);
    delayMicroseconds(5);
    digitalWrite(s_sda, HIGH);
    delayMicroseconds(5);

    Wire.begin(s_sda, s_scl);
    Wire.setClock(400000u);
    configure_registers();
}
