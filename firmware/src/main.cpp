// ESP8266 + MPU6050 Coreless-Motor Mini-Quad Flight Controller Firmware
// Implements full FIRMWARE_PLAN architecture (M0-M5):
//   - 160 MHz CPU, WiFi modem-sleep disabled, deterministic 4-slot scheduler
//   - 1 kHz MPU6050 burst read + 9-clock I2C recovery + motion-gated gyro cal
//   - Notch + PT1 gyro filtering, 250 Hz Mahony attitude, 1 kHz cascade PID
//   - Quad-X attitude-priority mixer + brushed deadband comp + phase-locked PWM
//   - ESP-NOW control RX + rising-edge arm safety + 3-stage failsafe ladder
//   - 20 Hz ESP-NOW/UDP telemetry + live OTA parameter tuning service

#include <Arduino.h>
#include <ESP8266WiFi.h>
#include <user_interface.h>
#include <math.h>
#include <string.h>

#include "config/params.h"
#include "sched/scheduler.h"
#include "drivers/mpu6050.h"
#include "drivers/motors.h"
#include "drivers/battery.h"
#include "drivers/led.h"
#include "link/protocol.h"
#include "link/espnow_rx.h"
#include "link/udp_telem.h"
#include "control/filter.h"
#include "control/attitude.h"
#include "control/pid.h"
#include "control/mixer.h"
#include "control/state_machine.h"

#ifndef ESP8266_MPFC_RATE_LOOP_HZ
#define ESP8266_MPFC_RATE_LOOP_HZ 1000
#endif
#ifndef ESP8266_MPFC_ATT_HZ
#define ESP8266_MPFC_ATT_HZ 250
#endif
#ifndef ESP8266_MPFC_RADIO_HZ
#define ESP8266_MPFC_RADIO_HZ 250
#endif
#ifndef ESP8266_MPFC_HOUSEKEEP_HZ
#define ESP8266_MPFC_HOUSEKEEP_HZ 100
#endif
#ifndef ESP8266_MPFC_TELEM_HZ
#define ESP8266_MPFC_TELEM_HZ 20
#endif

#define ATT_DIV          (ESP8266_MPFC_RATE_LOOP_HZ / ESP8266_MPFC_ATT_HZ)
#define DEG_TO_RAD_F     0.0174532925f
#define RC_DEADBAND      12
#define ACRO_MAX_DPS     250.0f
#define YAW_MAX_DPS      180.0f
#define BENCH_CAP_DUTY   150u

// Motor pin mapping: M1=FR(GPIO12), M2=RR(GPIO13), M3=RL(GPIO14), M4=FL(GPIO15)
static const int MOTOR_PINS[MOT_COUNT] = {12, 13, 14, 15};

static scheduler_t    s_sched;
static fc_sm_t        s_sm;
static mpu_t          s_imu;
static mahony_t       s_mah;
static attitude_t     s_att;

static biquad_notch_t s_notch_g[3];
static pt1_t          s_lpf_g[3];
static fc_pid_t       s_pid_rate[3];    // Roll, Pitch, Yaw inner rate loops
static fc_pid_t       s_pid_angle[2];   // Roll, Pitch outer angle loops

static mpfc_ctrl_pkt_t s_ctrl;
static bool            s_have_ctrl      = false;
static uint32_t        s_last_ctrl_ms   = 0;
static float           s_gyro_dps[3]    = {0.0f, 0.0f, 0.0f};
static float           s_accel_g[3]     = {0.0f, 0.0f, 1.0f};
static float           s_angle_sp_r     = 0.0f;  // Outer loop rate setpoint (rad/s)
static float           s_angle_sp_p     = 0.0f;
static uint16_t        s_last_thr_cmd   = 0;
static mixer_out_t     s_mix_out        = {{0, 0, 0, 0}};
static uint8_t         s_consec_imu_err = 0;
static bool            s_imu_healthy    = false;
static bool            s_imu_calibrated = false;
static uint8_t         s_telem_seq      = 0;

static uint32_t clock_micros(void) {
    return micros();
}

static inline float deg2rad(float d) {
    return d * DEG_TO_RAD_F;
}

static void apply_live_params(uint8_t changed_id) {
    const float fast_dt = 1.0f / (float)ESP8266_MPFC_RATE_LOOP_HZ;
    const float att_dt  = 1.0f / (float)ESP8266_MPFC_ATT_HZ;

    bool update_notch = (changed_id == PARAM_GYRO_NOTCH_HZ) ||
                        (changed_id == PARAM_GYRO_NOTCH_BW) ||
                        (changed_id == 0xFFu);
    for (int a = 0; a < 3; a++) {
        if (update_notch) {
            notch_init(&s_notch_g[a], g_params.gyro_notch_hz,
                       g_params.gyro_notch_bw, (float)ESP8266_MPFC_RATE_LOOP_HZ);
        }
        pt1_set_cutoff(&s_lpf_g[a], g_params.gyro_lpf_hz, fast_dt);
    }

    pid_set_gains(&s_pid_rate[0], g_params.kp_rate, g_params.ki_rate, g_params.kd_rate);
    pid_set_gains(&s_pid_rate[1], g_params.kp_rate, g_params.ki_rate, g_params.kd_rate);
    pid_set_gains(&s_pid_rate[2], g_params.kp_yaw,  g_params.ki_yaw,  0.0f);
    pt1_set_cutoff(&s_pid_rate[0].d_lpf, g_params.dterm_lpf_hz, fast_dt);
    pt1_set_cutoff(&s_pid_rate[1].d_lpf, g_params.dterm_lpf_hz, fast_dt);

    pid_set_gains(&s_pid_angle[0], g_params.kp_angle, 0.0f, 0.0f);
    pid_set_gains(&s_pid_angle[1], g_params.kp_angle, 0.0f, 0.0f);
    (void)att_dt;

    s_mah.kp = g_params.mah_kp;
    s_mah.ki = g_params.mah_ki;

    motors_set_deadband(g_params.motor_deadband);
    motors_set_trim(g_params.motor_trim);
    battery_configure(g_params.adc_scale_mv, g_params.batt_warn_mv, g_params.batt_crit_mv);

    s_sm.fs_disarm_ms = g_params.fs_disarm_ms;
}

static void reset_controllers(void) {
    for (int i = 0; i < 3; i++) pid_reset(&s_pid_rate[i]);
    for (int i = 0; i < 2; i++) pid_reset(&s_pid_angle[i]);
    s_angle_sp_r = 0.0f;
    s_angle_sp_p = 0.0f;
}

// -----------------------------------------------------------------------------
// Slot 0 (1000 Hz): IMU read, filtering, 250 Hz attitude/angle, 1 kHz rate+mix
// -----------------------------------------------------------------------------
static void slot_fast_control(float dt_s, uint32_t /*now_us*/) {
    uint32_t now_ms = millis();

    if (!mpu_read(&s_imu)) {
        s_consec_imu_err++;
        if (s_consec_imu_err == 3u) {
            mpu_bus_recover();
        }
        if (s_consec_imu_err >= 20u) {
            s_imu_healthy = false;
            s_imu_calibrated = false;  // Require a fresh still calibration after bus fault
            motors_off();
            sm_force_disarm(&s_sm);
        }
        return;
    }
    s_consec_imu_err = 0;
    s_imu_healthy = (now_ms - s_imu.last_ok_ms) <= 50u;

    float raw_g[3];
    mpu_scale_dps_g(&s_imu, raw_g, s_accel_g);
    for (int a = 0; a < 3; a++) {
        float notched = notch_update(&s_notch_g[a], raw_g[a]);
        s_gyro_dps[a] = pt1_update(&s_lpf_g[a], notched);
    }

    // Channel defaults if no packet received yet
    uint16_t ch_r   = s_have_ctrl ? s_ctrl.ch[0] : MPFC_CH_MID_VAL;
    uint16_t ch_p   = s_have_ctrl ? s_ctrl.ch[1] : MPFC_CH_MID_VAL;
    uint16_t ch_thr = s_have_ctrl ? s_ctrl.ch[2] : MPFC_CH_MIN_VAL;
    uint16_t ch_y   = s_have_ctrl ? s_ctrl.ch[3] : MPFC_CH_MID_VAL;
    uint8_t  mode   = s_have_ctrl ? s_ctrl.mode  : (uint8_t)MPFC_MODE_SAFE;

    int16_t stick_r = apply_deadband_rc((int16_t)ch_r - (int16_t)MPFC_CH_MID_VAL, RC_DEADBAND);
    int16_t stick_p = apply_deadband_rc((int16_t)ch_p - (int16_t)MPFC_CH_MID_VAL, RC_DEADBAND);
    int16_t stick_y = apply_deadband_rc((int16_t)ch_y - (int16_t)MPFC_CH_MID_VAL, RC_DEADBAND);
    const float norm_scale = 1.0f / (float)(800 - RC_DEADBAND);
    float norm_r = (float)stick_r * norm_scale;
    float norm_p = (float)stick_p * norm_scale;
    float norm_y = (float)stick_y * norm_scale;

    // Attitude & outer angle loop @ 250 Hz (every ATT_DIV ticks)
    static uint8_t att_tick = 0;
    static float   att_dt_accum = 0.0f;
    att_dt_accum += dt_s;
    if (++att_tick >= ATT_DIV) {
        mahony_update(&s_mah,
                      deg2rad(s_gyro_dps[0]),
                      deg2rad(s_gyro_dps[1]),
                      deg2rad(s_gyro_dps[2]),
                      s_accel_g[0], s_accel_g[1], s_accel_g[2],
                      att_dt_accum, true);
        mahony_get_attitude(&s_mah, &s_att);

        float target_roll_rad  = 0.0f;
        float target_pitch_rad = 0.0f;
        if (s_sm.state == ST_ARMED) {
            float max_rad = deg2rad(g_params.max_angle_deg);
            if (mode == MPFC_MODE_LAUNCH) max_rad *= 0.5f;  // Gentle bank in LAUNCH
            target_roll_rad  = norm_r * max_rad;
            target_pitch_rad = norm_p * max_rad;
        }
        // In ST_FAILSAFE, target_roll_rad = target_pitch_rad = 0 (auto-level)
        s_angle_sp_r = pid_update(&s_pid_angle[0],
                                  target_roll_rad - s_att.roll_rad,
                                  s_att.roll_rad, att_dt_accum);
        s_angle_sp_p = pid_update(&s_pid_angle[1],
                                  target_pitch_rad - s_att.pitch_rad,
                                  s_att.pitch_rad, att_dt_accum);
        att_tick = 0;
        att_dt_accum = 0.0f;
    }

    // Inner rate loop & motor mixer @ 1000 Hz
    fc_state_t st = s_sm.state;
    if (st == ST_ARMED || st == ST_FAILSAFE) {
        float rate_sp_r = s_angle_sp_r;
        float rate_sp_p = s_angle_sp_p;
        float rate_sp_y = 0.0f;

        if (st == ST_ARMED) {
            if (mode == MPFC_MODE_ACRO) {
                rate_sp_r = norm_r * deg2rad(ACRO_MAX_DPS);
                rate_sp_p = norm_p * deg2rad(ACRO_MAX_DPS);
            }
            rate_sp_y = norm_y * deg2rad(YAW_MAX_DPS);
        }

        int32_t throttle = 0;
        if (st == ST_ARMED) {
            if (ch_thr > MPFC_CH_MIN_VAL) {
                throttle = ((int32_t)(ch_thr - MPFC_CH_MIN_VAL) * MOT_MAX) /
                           (int32_t)(MPFC_CH_MAX_VAL - MPFC_CH_MIN_VAL);
            }
            if ((mode == MPFC_MODE_SAFE || mode == MPFC_MODE_LAUNCH) &&
                throttle > (int32_t)g_params.safe_throttle_max) {
                throttle = (int32_t)g_params.safe_throttle_max;
            }
            s_last_thr_cmd = (uint16_t)throttle;
        } else {
            // ST_FAILSAFE: controlled auto-level descent ramp
            throttle = (int32_t)sm_failsafe_throttle(&s_sm, now_ms);
        }

        // Pre-emptive battery brownout sag limiter (FIRMWARE_PLAN M1.3)
        throttle = (int32_t)((float)throttle * battery_throttle_scale());

        // Bench test-stand safety cap (FIRMWARE_PLAN §5)
        bool bench_cap = s_have_ctrl && ((s_ctrl.flags & MPFC_FLAG_BENCH_CAP) != 0u);
        motors_set_cap(bench_cap ? BENCH_CAP_DUTY : MOT_MAX);

        if (throttle <= 15) {
            // Keep PID integrators zeroed at idle throttle on the ground
            reset_controllers();
            memset(&s_mix_out, 0, sizeof(s_mix_out));
            motors_off();
        } else {
            float meas_r = deg2rad(s_gyro_dps[0]);
            float meas_p = deg2rad(s_gyro_dps[1]);
            float meas_y = deg2rad(s_gyro_dps[2]);

            float out_r = pid_update(&s_pid_rate[0], rate_sp_r - meas_r, meas_r, dt_s);
            float out_p = pid_update(&s_pid_rate[1], rate_sp_p - meas_p, meas_p, dt_s);
            float out_y = pid_update(&s_pid_rate[2], rate_sp_y - meas_y, meas_y, dt_s);

            mixer_compute(throttle,
                          (int32_t)out_r, (int32_t)out_p, (int32_t)out_y,
                          true, &s_mix_out);
            motors_write(s_mix_out.m);
        }
    } else {
        reset_controllers();
        s_last_thr_cmd = 0;
        memset(&s_mix_out, 0, sizeof(s_mix_out));
        motors_off();
    }
}

// -----------------------------------------------------------------------------
// Slot 1 (250 Hz): Drain ESP-NOW RX ring buffer & update arming/failsafe SM
// -----------------------------------------------------------------------------
static void slot_radio_sm(float /*dt_s*/, uint32_t /*now_us*/) {
    uint32_t now_ms = millis();
    mpfc_ctrl_pkt_t pkt;
    static bool cal_flag_prev = false;

    while (link_poll_ctrl(&pkt)) {
        s_ctrl = pkt;
        s_have_ctrl = true;
        s_last_ctrl_ms = now_ms;
        sm_on_link_packet(&s_sm, now_ms);

        // Calibration is a blocking operation: run once per request rising edge,
        // never five times for the transmitter's repeated request frames.
        bool cal_flag = (pkt.flags & MPFC_FLAG_CALIBRATE) != 0u;
        bool cal_requested = cal_flag && !cal_flag_prev;
        cal_flag_prev = cal_flag;
        if (s_sm.state == ST_DISARMED && cal_requested) {
            led_set_pattern(LED_PAT_BOOT_CAL);
            bool cal_ok = mpu_calibrate(500);
            s_imu_calibrated = cal_ok;
            if (cal_ok) {
                mpu_get_bias(g_params.gyro_bias_dps);
                if (mpu_read(&s_imu)) {
                    mpu_scale_dps_g(&s_imu, nullptr, s_accel_g);
                    mahony_align_accel(&s_mah, s_accel_g[0], s_accel_g[1], s_accel_g[2]);
                } else {
                    s_imu_calibrated = false;
                    mahony_reset(&s_mah);
                }
                mahony_get_attitude(&s_mah, &s_att);
            }
            Serial.printf("[MPFC] Gyro recalibration: %s\r\n", cal_ok ? "OK" : "FAILED (keep craft still)");
        }
    }

    bool link_fresh = s_have_ctrl &&
                      ((uint32_t)(now_ms - s_last_ctrl_ms) < (uint32_t)g_params.fs_hold_ms);

    float gyro_norm = sqrtf(s_gyro_dps[0] * s_gyro_dps[0] +
                            s_gyro_dps[1] * s_gyro_dps[1] +
                            s_gyro_dps[2] * s_gyro_dps[2]);

    sm_inputs_t sm_in;
    sm_in.link_ok         = link_fresh;
    sm_in.imu_ok          = s_imu_healthy;
    sm_in.imu_calibrated  = s_imu_calibrated;
    sm_in.arm_switch      = s_have_ctrl && ((s_ctrl.flags & MPFC_FLAG_ARM) != 0u) &&
                            (s_ctrl.mode != MPFC_MODE_DISARMED);
    sm_in.throttle_ch     = s_have_ctrl ? s_ctrl.ch[2] : MPFC_CH_MAX_VAL;
    sm_in.abs_roll_deg    = fabsf(s_att.roll_deg);
    sm_in.abs_pitch_deg   = fabsf(s_att.pitch_deg);
    sm_in.gyro_norm_dps   = gyro_norm;
    sm_in.batt_mv         = battery_get_mv();
    sm_in.batt_arm_min_mv = g_params.batt_arm_min_mv;

    fc_state_t prev_st = s_sm.state;
    fc_state_t next_st = sm_update(&s_sm, now_ms, &sm_in, s_last_thr_cmd);
    if (prev_st != next_st && next_st == ST_ARMED) {
        reset_controllers();
    }
    if (next_st == ST_DISARMED) {
        motors_off();
    }
}

// -----------------------------------------------------------------------------
// Slot 2 (100 Hz): Battery ADC filter, LED status pattern, UDP param service
// -----------------------------------------------------------------------------
static void slot_housekeeping(float /*dt_s*/, uint32_t /*now_us*/) {
    uint32_t now_ms = millis();
    battery_update(now_ms);
    udp_telem_poll(s_sm.state == ST_DISARMED);

    if (!s_imu_healthy) {
        led_set_pattern(LED_PAT_FAULT);
    } else if (s_sm.state == ST_FAILSAFE) {
        led_set_pattern(LED_PAT_FAILSAFE);
    } else if (battery_get_state() != BATT_STATE_OK) {
        led_set_pattern(LED_PAT_LOW_BATT);
    } else if (s_sm.state == ST_ARMED) {
        led_set_pattern(LED_PAT_ARMED);
    } else if (s_sm.arm_block_flags == ARM_OK) {
        led_set_pattern(LED_PAT_DISARMED_READY);
    } else {
        led_set_pattern(LED_PAT_DISARMED_BLOCKED);
    }
    led_update(now_ms);
    yield();
}

// -----------------------------------------------------------------------------
// Slot 3 (20 Hz): Downlink telemetry over ESP-NOW & UDP (+ 2 Hz bench Serial)
// -----------------------------------------------------------------------------
static void slot_telemetry(float /*dt_s*/, uint32_t /*now_us*/) {
    uint32_t now_ms = millis();

    // Non-blocking 2 Hz USB Serial status ONLY while disarmed (zero UART cost in flight)
    static uint8_t s_serial_div = 0;
    if (s_sm.state == ST_DISARMED && (++s_serial_div >= 10u)) {
        s_serial_div = 0;
        if (Serial.availableForWrite() >= 96) {
            Serial.printf("[MPFC] DISARM R:%+5.1f P:%+5.1f Y:%+5.1f deg | "
                          "Vbat:%4umV | LQ:%3u%% | ArmBlk:0x%02X | Loop:%uus\r\n",
                          s_att.roll_deg, s_att.pitch_deg, s_att.yaw_deg,
                          (unsigned)battery_get_mv(),
                          (unsigned)link_lq(now_ms),
                          (unsigned)s_sm.arm_block_flags,
                          (unsigned)s_sched.last_fast_exec_us);
        }
    }

    if (!g_params.telem_enable) return;

    uint16_t applied_mot[MOT_COUNT];
    motors_get_applied(applied_mot);

    mpfc_telem_pkt_t pkt;
    pkt.seq        = s_telem_seq++;
    pkt.roll_cdeg  = (int16_t)(s_att.roll_deg  * 100.0f);
    pkt.pitch_cdeg = (int16_t)(s_att.pitch_deg * 100.0f);
    pkt.yaw_cdeg   = (int16_t)(s_att.yaw_deg   * 100.0f);
    for (int i = 0; i < 4; i++) {
        pkt.mot[i] = applied_mot[i];
    }
    pkt.batt_mv    = battery_get_mv();
    pkt.rssi_dbm   = link_rssi();
    pkt.state      = (uint8_t)s_sm.state;
    pkt.arm_flags  = s_sm.arm_block_flags;
    pkt.lq         = link_lq(now_ms);
    pkt.loop_us    = (s_sched.last_fast_exec_us > 65535u)
                     ? (uint16_t)65535u
                     : (uint16_t)s_sched.last_fast_exec_us;
    mpfc_telem_finalize(&pkt);

    link_send_telem(&pkt);
    if (udp_telem_has_init) {
        telem_push_packet(&pkt);
    }
}

void setup() {
    // 1. Pull motor MOSFET gates LOW immediately before any peripheral startup
    motors_preinit_safe(MOTOR_PINS);
    system_update_cpu_freq(160);

    Serial.begin(115200);
    Serial.println();
    Serial.println(F("[MPFC] ESP8266 + MPU6050 Flight Controller booting @ 160 MHz"));
    led_init(16, true);
    led_set_pattern(LED_PAT_BOOT_CAL);
    led_update(millis());

    // 2. Load persisted params (or safe defaults on first boot / CRC mismatch)
    bool loaded = params_load();
    Serial.printf("[MPFC] Params: %s\r\n", loaded ? "EEPROM CRC OK" : "Defaults applied");

    // 3. Initialize motors & battery monitor
    motors_init(MOTOR_PINS, g_params.motor_deadband);
    motors_set_trim(g_params.motor_trim);
    battery_init(g_params.adc_scale_mv, g_params.batt_warn_mv, g_params.batt_crit_mv);

    // 4. Initialize WiFi with modem sleep disabled for low-jitter ESP-NOW + SoftAP UDP
    WiFi.persistent(false);
    uint8_t wifi_ch = (g_params.wifi_channel >= 1u && g_params.wifi_channel <= 13u)
                      ? g_params.wifi_channel : 1u;
    if (g_params.telem_enable) {
        WiFi.mode(WIFI_AP_STA);
        WiFi.disconnect();
        WiFi.softAP("MPFC-DRONE", "mpfc1234", wifi_ch, false, 2);
    } else {
        WiFi.mode(WIFI_STA);
        WiFi.disconnect();
    }
    WiFi.setSleepMode(WIFI_NONE_SLEEP);
    WiFi.setOutputPower(17.5f);
    link_init(g_params.ground_mac, wifi_ch);
    if (g_params.telem_enable) {
        udp_telem_init(MPFC_UDP_PORT, apply_live_params);
    }
    Serial.printf("[MPFC] Drone STA MAC (for ESP-NOW TX): %s | Ch: %u\r\n",
                  WiFi.macAddress().c_str(), (unsigned)wifi_ch);
    if (g_params.telem_enable) {
        Serial.printf("[MPFC] SoftAP 'MPFC-DRONE' up at %s:%u\r\n",
                      WiFi.softAPIP().toString().c_str(), (unsigned)MPFC_UDP_PORT);
    }

    // 5. Initialize MPU6050; blink fault code safely if sensor is disconnected
    while (!mpu_init(4, 5)) {
        Serial.println(F("[MPFC] FAULT: MPU6050 not detected on SDA=GPIO4 SCL=GPIO5! Retrying..."));
        led_set_pattern(LED_PAT_FAULT);
        for (int i = 0; i < 20; i++) {
            led_update(millis());
            delay(50);
        }
    }
    s_imu_healthy = true;

    // 6. Restore persisted gyro bias, then attempt fresh motionless calibration
    mpu_set_bias(g_params.gyro_bias_dps[0],
                 g_params.gyro_bias_dps[1],
                 g_params.gyro_bias_dps[2]);
    delay(300);
    bool cal_ok = mpu_calibrate(1000);
    s_imu_calibrated = cal_ok;
    if (cal_ok) {
        mpu_get_bias(g_params.gyro_bias_dps);
        if (!loaded) params_save();
    }
    Serial.printf("[MPFC] MPU6050 ready | Cal:%s | Bias:[%+.2f, %+.2f, %+.2f] dps | Vbat:%umV\r\n",
                  cal_ok ? "OK" : "BLOCKED(keep still; retry)",
                  g_params.gyro_bias_dps[0],
                  g_params.gyro_bias_dps[1],
                  g_params.gyro_bias_dps[2],
                  (unsigned)battery_get_mv());

    // 7. Initialize filters, attitude estimator, cascade PIDs, and state machine
    const float fast_dt = 1.0f / (float)ESP8266_MPFC_RATE_LOOP_HZ;
    const float att_dt  = 1.0f / (float)ESP8266_MPFC_ATT_HZ;
    for (int a = 0; a < 3; a++) {
        notch_init(&s_notch_g[a], g_params.gyro_notch_hz,
                   g_params.gyro_notch_bw, (float)ESP8266_MPFC_RATE_LOOP_HZ);
        pt1_init(&s_lpf_g[a], g_params.gyro_lpf_hz, fast_dt);
    }
    mahony_init(&s_mah, g_params.mah_kp, g_params.mah_ki);
    if (mpu_read(&s_imu)) {
        mpu_scale_dps_g(&s_imu, nullptr, s_accel_g);
        mahony_align_accel(&s_mah, s_accel_g[0], s_accel_g[1], s_accel_g[2]);
    }
    mahony_get_attitude(&s_mah, &s_att);

    // Rate PID outputs in mixer units (-400..+400), I-term clamped to +/-180
    pid_init(&s_pid_rate[0], g_params.kp_rate, g_params.ki_rate, g_params.kd_rate,
             180.0f, 400.0f, g_params.dterm_lpf_hz, fast_dt);
    pid_init(&s_pid_rate[1], g_params.kp_rate, g_params.ki_rate, g_params.kd_rate,
             180.0f, 400.0f, g_params.dterm_lpf_hz, fast_dt);
    pid_init(&s_pid_rate[2], g_params.kp_yaw,  g_params.ki_yaw,  0.0f,
             150.0f, 300.0f, 0.0f, fast_dt);

    // Outer angle P loop outputs target rate in rad/s (clamped +/-4.5 rad/s ~ 258 dps)
    pid_init(&s_pid_angle[0], g_params.kp_angle, 0.0f, 0.0f, 1.0f, 4.5f, 0.0f, att_dt);
    pid_init(&s_pid_angle[1], g_params.kp_angle, 0.0f, 0.0f, 1.0f, 4.5f, 0.0f, att_dt);

    sm_init(&s_sm, FS_DEFAULT_LEVEL_MS, g_params.fs_disarm_ms);

    // 8. Register deterministic scheduler slots
    sched_init(&s_sched, clock_micros);
    sched_add_slot(&s_sched, "imu_ctrl",  ESP8266_MPFC_RATE_LOOP_HZ,  slot_fast_control);
    sched_add_slot(&s_sched, "radio_sm",  ESP8266_MPFC_RADIO_HZ,      slot_radio_sm);
    sched_add_slot(&s_sched, "housekeep", ESP8266_MPFC_HOUSEKEEP_HZ,  slot_housekeeping);
    sched_add_slot(&s_sched, "telemetry", ESP8266_MPFC_TELEM_HZ,      slot_telemetry);
}

void loop() {
    sched_run(&s_sched);
}
