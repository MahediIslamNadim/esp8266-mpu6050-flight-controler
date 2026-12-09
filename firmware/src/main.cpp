// ESP8266 + MPU6050 brushed mini-quad flight controller.
// Skeleton entry point wiring all subsystems (plan §2 architecture).
#include <Arduino.h>
#include <ESP8266WiFi.h>
#include <user_interface.h>
#include <string.h>

#include "drivers/mpu6050.h"
#include "drivers/motors.h"
#include "link/espnow_rx.h"
#include "link/protocol.h"
#include "control/filter.h"
#include "control/pid.h"
#include "control/mixer.h"
#include "drivers/battery.h"
#include "link/udp_telem.h"
#include "control/state_machine.h"

#define LOOP_HZ      ESP8266_MPFC_RATE_LOOP_HZ
#define ATT_DIV      (LOOP_HZ / ESP8266_MPFC_ATT_HZ)
#define LINK_TIMEOUT_MS 200

static const int MOTOR_PINS[MOT_COUNT] = {12, 13, 14, 15}; // FR RR RL FL
static const uint8_t GROUND_MAC[6]     = {0x12, 0x34, 0x56, 0x78, 0x9A, 0xBC}; // TODO: set

static fc_sm_t  sm;
static mpu_t    imu;
static mahony_t mah;
static pid_t    pid_roll_rate, pid_pitch_rate, pid_yaw_rate;
static pid_t    pid_roll_angle, pid_pitch_angle;
static pt1_t    f_gx, f_gy, f_gz;
static uint32_t last_ctrl_ms = 0, last_loop_us = 0;

static float rad(float d) { return d * 0.017453292f; }

void setup() {
    Serial.begin(115200);
    WiFi.persistent(false);
    WiFi.mode(WIFI_STA);
    WiFi.disconnect();
    wifi_set_channel(1);              // ESP-NOW on fixed channel (plan §1.5)

    motors_init(MOTOR_PINS);
    if (!mpu_init()) {                // hard fault -> LED blink forever
        while (true) { digitalWrite(16, !digitalRead(16)); delay(100); }
    }
    delay(500);                       // board must be still
    mpu_calibrate(1000);              // gyro bias (plan M0 gate)

    mahony_init(&mah, 0.5f, 0.05f);
    // Starting gains — tune in M4 (plan §4).
    pid_init(&pid_roll_rate,  0.4f, 0.05f, 0.005f, 200, 500);
    pid_init(&pid_pitch_rate, 0.4f, 0.05f, 0.005f, 200, 500);
    pid_init(&pid_yaw_rate,   0.6f, 0.10f, 0.0f,   200, 300);
    pid_init(&pid_roll_angle, 2.0f, 0.0f,  0.0f,   100, 150);   // outputs rad/s
    pid_init(&pid_pitch_angle,2.0f, 0.0f,  0.0f,   100, 150);

    pt1_init(&f_gx, 60, 1.0f / LOOP_HZ);
    pt1_init(&f_gy, 60, 1.0f / LOOP_HZ);
    pt1_init(&f_gz, 60, 1.0f / LOOP_HZ);

    sm_init(&sm);
    link_init(GROUND_MAC);
    last_loop_us = micros();
}

// Per-axis gyro dps with bias removed, scaled 16.4 LSB/dps.
static void gyro_dps(mpu_t *s, float out[3]) {
    out[0] = s->gx / 16.4f - imu.bias_gx;
    out[1] = s->gy / 16.4f - imu.bias_gy;
    out[2] = s->gz / 16.4f - imu.bias_gz;
}

void loop() {
    uint32_t now = micros();
    if (now - last_loop_us < 1000000 / LOOP_HZ) return;
    float dt = (now - last_loop_us) * 1e-6f;
    last_loop_us = now;
    uint32_t now_ms = millis();

    // --- radio ---
    mpfc_ctrl_pkt_t ctrl;
    bool link_ok = false;
    uint16_t ch[MPFC_CH_MAX] = {1000, 1000, 0, 1000, 0, 0, 0, 0}; // failsafe values
    while (link_poll_ctrl(&ctrl)) {
        last_ctrl_ms = now_ms;
        sm_on_link_packet(&sm, now_ms);
        for (int i = 0; i < MPFC_CH_MAX; i++) ch[i] = ctrl.ch[i];
    }
    link_ok = (now_ms - last_ctrl_ms) < LINK_TIMEOUT_MS;
    fc_state_t st = sm_update(&sm, now_ms, link_ok);

    // --- sensors ---
    if (!mpu_read(&imu) || now_ms - imu.last_ok_ms > 50) {   // plan risk #3
        motors_off(); sm_init(&sm);
        return;
    }
    float g[3]; gyro_dps(&imu, g);
    g[0] = pt1_update(&f_gx, g[0]);
    g[1] = pt1_update(&f_gy, g[1]);
    g[2] = pt1_update(&f_gz, g[2]);

    static uint16_t tick = 0;
    tick++;

    float roll = 0, pitch = 0, yaw = 0;
    if (tick % ATT_DIV == 0) {   // attitude + angle loop at 250 Hz
        float ax = imu.ax, ay = imu.ay, az = imu.az;
        mahony_update(&mah, rad(g[0]), rad(g[1]), rad(g[2]), ax, ay, az, dt * ATT_DIV);
        mahony_euler(&mah, &roll, &pitch, &yaw);
    }

    mixer_out_t mo;
    if (st == ST_ARMED) {
        // angle mode: stick tilt -> rate setpoint; acro: stick -> rate directly
        float rate_set_r = pid_update(&pid_roll_angle, rad((ch[0] - 1000) * 0.30f), roll, dt * ATT_DIV);
        float rate_set_p = pid_update(&pid_pitch_angle, rad((ch[1] - 1000) * 0.30f), pitch, dt * ATT_DIV);
        float rate_set_y = rad((ch[3] - 1000) * 0.30f);

        float r_out = pid_update(&pid_roll_rate,  rate_set_r - rad(g[0]), rad(g[0]), dt);
        float p_out = pid_update(&pid_pitch_rate, rate_set_p - rad(g[1]), rad(g[1]), dt);
        float y_out = pid_update(&pid_yaw_rate,   rate_set_y - rad(g[2]), rad(g[2]), dt);

        int32_t throttle = (int32_t)((ch[2] - 200) * MOT_MAX / 1600); // 200..1800 -> 0..1000
        if (st == ST_FAILSAFE) throttle = throttle * 4 / 10;          // decay descent
        mixer_compute(throttle, (int32_t)r_out, (int32_t)p_out, (int32_t)y_out, true, &mo);
        motors_write(mo.m);
    } else {
        pid_reset(&pid_roll_rate); pid_reset(&pid_pitch_rate); pid_reset(&pid_yaw_rate);
        pid_reset(&pid_roll_angle); pid_reset(&pid_pitch_angle);
        motors_off();
    }

    // --- Telemetry Upstream ---
    uint16_t battery_mv = battery_get_mv();
    
    mpfc_telem_pkt_t telem_pkt = {
        .roll  = (int16_t)(roll  * 100),
        .pitch = (int16_t)(pitch * 100),
        .yaw   = (int16_t)(yaw   * 100),
        .mot[0] = mo.m[0], .mot[1] = mo.m[1], .mot[2] = mo.m[2], .mot[3] = mo.m[3],
        .batt_mv = battery_mv,
        .rssi_dbm = link_rssi(),
        .state = st,
        .lq = 100  // Will-term next correct udp ssh
    };
    
    if (udp_telem_has_init) {
        telem_push_packet(&telem_pkt);
    }

}
