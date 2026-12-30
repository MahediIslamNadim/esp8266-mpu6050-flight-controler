// Host-native unit & closed-loop simulation test suite for flight-core modules.
// Runs via `pio test -e native` or standalone `g++ -std=c++11`.

#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

#include "../../src/config/params.h"
#include "../../src/control/attitude.h"
#include "../../src/control/filter.h"
#include "../../src/control/mixer.h"
#include "../../src/control/pid.h"
#include "../../src/control/state_machine.h"
#include "../../src/link/protocol.h"
#include "../../src/sched/scheduler.h"

#define CHECK(cond)                                                        \
    do {                                                                   \
        if (!(cond)) {                                                     \
            fprintf(stderr, "FAIL [%s:%d]: %s\n", __FILE__, __LINE__, #cond); \
            return 1;                                                      \
        }                                                                  \
    } while (0)

static int test_protocol_and_crc(void) {
    mpfc_ctrl_pkt_t ctrl;
    memset(&ctrl, 0, sizeof(ctrl));
    ctrl.seq = 10;
    ctrl.flags = MPFC_FLAG_ARM;
    ctrl.mode = MPFC_MODE_SAFE;
    for (int i = 0; i < 8; i++) ctrl.ch[i] = 1000;
    ctrl.ch[2] = 200;
    mpfc_ctrl_finalize(&ctrl);
    CHECK(mpfc_ctrl_validate(&ctrl));

    // Corrupt 1 bit -> CRC must reject
    ctrl.ch[0] ^= 0x0001u;
    CHECK(!mpfc_ctrl_validate(&ctrl));
    ctrl.ch[0] ^= 0x0001u;
    CHECK(mpfc_ctrl_validate(&ctrl));

    // Out-of-range channel -> reject even if CRC recomputed
    ctrl.ch[2] = 1999;
    mpfc_ctrl_finalize(&ctrl);
    CHECK(!mpfc_ctrl_validate(&ctrl));
    ctrl.ch[2] = 200;

    // Unknown modes/flags must not bypass SAFE throttle handling.
    ctrl.mode = 99;
    mpfc_ctrl_finalize(&ctrl);
    CHECK(!mpfc_ctrl_validate(&ctrl));
    ctrl.mode = MPFC_MODE_SAFE;
    ctrl.flags |= 0x80u;
    mpfc_ctrl_finalize(&ctrl);
    CHECK(!mpfc_ctrl_validate(&ctrl));

    // Sequence wrap-around (254 -> 255 -> 0 -> 1)
    CHECK(mpfc_seq_is_newer(11, 10));
    CHECK(!mpfc_seq_is_newer(10, 10));
    CHECK(!mpfc_seq_is_newer(9, 10));
    CHECK(mpfc_seq_is_newer(0, 255));
    CHECK(mpfc_seq_is_newer(2, 254));
    CHECK(!mpfc_seq_is_newer(254, 2));

    // Telemetry & param packet framing
    mpfc_telem_pkt_t tel;
    memset(&tel, 0, sizeof(tel));
    tel.roll_cdeg = -125;
    tel.batt_mv = 3850;
    mpfc_telem_finalize(&tel);
    CHECK(mpfc_telem_validate(&tel));

    mpfc_param_pkt_t par;
    par.cmd = MPFC_PARAM_CMD_SET;
    par.param_id = PARAM_KP_RATE;
    par.value = 62.5f;
    mpfc_param_finalize(&par);
    CHECK(mpfc_param_validate(&par));
    return 0;
}

static int test_params_persistence_and_bounds(void) {
    params_defaults();
    CHECK(g_params.crc == params_compute_crc(&g_params));

    CHECK(params_set_by_id(PARAM_KP_RATE, 72.0f));
    CHECK(!params_set_by_id(PARAM_KP_RATE, -5.0f));   // Negative PID rejected
    CHECK(!params_set_by_id(PARAM_KP_RATE, 9999.0f)); // Out-of-bounds rejected
    CHECK(!params_set_by_id(PARAM_KP_RATE, NAN));     // NaN rejected
    CHECK(!params_set_by_id(PARAM_FS_DISARM_MS, 400.0f));  // Must exceed 500ms fs_level_ms
    CHECK(params_set_by_id(PARAM_FS_DISARM_MS, 1200.0f));

    float v = 0.0f;
    CHECK(params_get_by_id(PARAM_KP_RATE, &v) && fabsf(v - 72.0f) < 1e-4f);
    CHECK(params_save());

    g_params.kp_rate = 10.0f;
    CHECK(params_load());
    CHECK(fabsf(g_params.kp_rate - 72.0f) < 1e-4f);
    return 0;
}

static int test_filters_and_deadband(void) {
    // PT1 step response approaches 1.0 monotonically
    pt1_t lpf;
    pt1_init(&lpf, 50.0f, 0.001f);
    float y = 0.0f;
    for (int i = 0; i < 100; i++) y = pt1_update(&lpf, 1.0f);
    CHECK(y > 0.99f && y <= 1.0f);

    // Biquad notch attenuates sine wave at center frequency (180 Hz @ 1 kHz)
    biquad_notch_t notch;
    notch_init(&notch, 180.0f, 40.0f, 1000.0f);
    float max_steady = 0.0f;
    for (int i = 0; i < 400; i++) {
        float x = sinf(2.0f * 3.14159265f * 180.0f * ((float)i * 0.001f));
        float out = notch_update(&notch, x);
        if (i > 250 && fabsf(out) > max_steady) max_steady = fabsf(out);
    }
    CHECK(max_steady < 0.05f);  // >26 dB rejection at center freq

    // RC & brushed motor deadband
    CHECK(apply_deadband_rc(8, 12) == 0);
    CHECK(apply_deadband_rc(-8, 12) == 0);
    CHECK(apply_deadband_rc(20, 12) == 8);
    CHECK(motor_deadband_comp(0, 60, 1000) == 0);
    CHECK(motor_deadband_comp(1, 60, 1000) >= 60);
    CHECK(motor_deadband_comp(1000, 60, 1000) == 1000);
    return 0;
}

static int test_mahony_attitude(void) {
    mahony_t m;
    mahony_init(&m, 1.5f, 0.05f);

    // Level [0, 0, +1g] -> 0 deg roll & pitch (even when ax == 0 and ay == 0!)
    for (int i = 0; i < 500; i++) {
        mahony_update(&m, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 1.0f, 0.004f, true);
    }
    attitude_t att;
    mahony_get_attitude(&m, &att);
    CHECK(fabsf(att.roll_deg) < 0.1f && fabsf(att.pitch_deg) < 0.1f);
    CHECK(attitude_is_level(&att, 15.0f));

    // +10 deg roll around +X (right side down -> normal force has +Y = sin(10 deg))
    float target_rad = 10.0f * 0.0174532925f;
    float ay = sinf(target_rad);
    float az = cosf(target_rad);
    for (int i = 0; i < 1500; i++) {
        mahony_update(&m, 0.0f, 0.0f, 0.0f, 0.0f, ay, az, 0.004f, true);
    }
    mahony_get_attitude(&m, &att);
    CHECK(fabsf(att.roll_deg - 10.0f) < 0.5f);
    CHECK(fabsf(att.pitch_deg) < 0.5f);

    // Instant gravity alignment at boot/re-cal (+12 deg roll, -8 deg pitch)
    float r_align =  12.0f * 0.0174532925f;
    float p_align =  -8.0f * 0.0174532925f;
    mahony_align_accel(&m,
                       -sinf(p_align),
                        cosf(p_align) * sinf(r_align),
                        cosf(p_align) * cosf(r_align));
    mahony_get_attitude(&m, &att);
    CHECK(fabsf(att.roll_deg  - 12.0f) < 0.05f);
    CHECK(fabsf(att.pitch_deg - (-8.0f)) < 0.05f);
    CHECK(fabsf(att.yaw_deg) < 0.05f);

    // Zero accel vector must never produce NaN
    mahony_update(&m, 0.1f, -0.1f, 0.05f, 0.0f, 0.0f, 0.0f, 0.004f, true);
    mahony_get_attitude(&m, &att);
    CHECK(!isnan(att.roll_deg) && !isnan(att.pitch_deg) && !isnan(att.yaw_deg));
    return 0;
}

static int test_pid_and_closed_loop_mixer_signs(void) {
    // Verify no first-sample D-term spike after pid_reset when measurement != 0
    fc_pid_t pid;
    pid_init(&pid, 10.0f, 5.0f, 2.0f, 100.0f, 400.0f, 50.0f, 0.001f);
    float first_out = pid_update(&pid, 0.0f, 1.5f, 0.001f);
    CHECK(fabsf(first_out) < 1e-5f);

    // Verify restoring negative feedback on ALL 3 AXES:
    //   M1=FR(0), M2=RR(1), M3=RL(2), M4=FL(3)
    mixer_out_t mo;

    // 1. +Roll disturbance (right side down -> roll > 0 -> roll_cmd < 0):
    //    Right motors (M1 FR, M2 RR) MUST exceed Left motors (M3 RL, M4 FL).
    mixer_compute(500, -80, 0, 0, true, &mo);
    CHECK(mo.m[0] > mo.m[3] && mo.m[1] > mo.m[2]);

    // 2. +Pitch disturbance (nose down -> pitch > 0 -> pitch_cmd < 0):
    //    Front motors (M1 FR, M4 FL) MUST exceed Rear motors (M2 RR, M3 RL).
    mixer_compute(500, 0, -80, 0, true, &mo);
    CHECK(mo.m[0] > mo.m[1] && mo.m[3] > mo.m[2]);

    // 3. +Yaw disturbance (CCW spin -> gz > 0 -> yaw_cmd < 0):
    //    CCW props (M1 FR, M3 RL -> CW frame reaction) MUST exceed CW props (M2, M4).
    mixer_compute(500, 0, 0, -80, true, &mo);
    CHECK(mo.m[0] > mo.m[1] && mo.m[2] > mo.m[3]);

    // 4. Crazyflie yaw desaturation: extreme yaw=500 near high throttle=900
    //    must preserve exact roll differential without saturating roll!
    mixer_compute(900, 120, 0, 500, true, &mo);
    int32_t left_avg  = ((int32_t)mo.m[2] + (int32_t)mo.m[3]) / 2;
    int32_t right_avg = ((int32_t)mo.m[0] + (int32_t)mo.m[1]) / 2;
    CHECK((left_avg - right_avg) == 240);
    for (int i = 0; i < 4; i++) CHECK(mo.m[i] <= MOT_MAX);
    return 0;
}

static int test_state_machine_and_failsafe_ladder(void) {
    fc_sm_t sm;
    sm_init(&sm, 500, 1500);

    sm_inputs_t in;
    in.link_ok         = true;
    in.imu_ok          = true;
    in.imu_calibrated  = true;
    in.arm_switch      = true;   // Powered up with switch already ON -> must block!
    in.throttle_ch     = 200;
    in.abs_roll_deg    = 2.0f;
    in.abs_pitch_deg   = 1.0f;
    in.gyro_norm_dps   = 1.5f;
    in.batt_mv         = 3850;
    in.batt_arm_min_mv = 3500;

    CHECK(sm_update(&sm, 100, &in, 0) == ST_DISARMED);
    CHECK((sm.arm_block_flags & ARM_SWITCH_LATCHED) != 0);

    // Cycle switch OFF -> clears latch
    in.arm_switch = false;
    CHECK(sm_update(&sm, 120, &in, 0) == ST_DISARMED);
    CHECK(sm.arm_block_flags == ARM_OK);

    // A skipped/failed motionless gyro calibration must block arming.
    in.arm_switch = true;
    in.imu_calibrated = false;
    CHECK(sm_update(&sm, 130, &in, 0) == ST_DISARMED);
    CHECK((sm.arm_block_flags & ARM_CAL_REQUIRED) != 0);
    in.imu_calibrated = true;

    // High throttle blocks arming
    in.throttle_ch = 500;
    CHECK(sm_update(&sm, 140, &in, 0) == ST_DISARMED);
    CHECK((sm.arm_block_flags & ARM_THROTTLE_HIGH) != 0);

    // Low throttle + level + good battery -> ARMED
    in.throttle_ch = 200;
    CHECK(sm_update(&sm, 160, &in, 0) == ST_ARMED);

    // Climb to hover throttle 480, then lose radio link at t=1000 ms
    CHECK(sm_update(&sm, 900, &in, 480) == ST_ARMED);
    in.link_ok = false;
    CHECK(sm_update(&sm, 1000, &in, 480) == ST_FAILSAFE);

    // Failsafe Stage 1 (t=1300 ms, +300 ms <= 500 ms): holds hover throttle 480
    CHECK(sm_failsafe_throttle(&sm, 1300) == 480);

    // Failsafe Stage 2 (t=2000 ms, +1000 ms, halfway through 500..1500 ms): ~330
    uint16_t mid_thr = sm_failsafe_throttle(&sm, 2000);
    CHECK(mid_thr > 250 && mid_thr < 400);

    // Failsafe Stage 3 (t=2500 ms, +1500 ms): auto-disarms & cuts motors to 0
    CHECK(sm_update(&sm, 2500, &in, mid_thr) == ST_DISARMED);
    CHECK(sm_failsafe_throttle(&sm, 2500) == 0);

    // Guard against misconfigured fs_disarm_ms <= fs_level_ms (no unsigned underflow)
    sm.state = ST_FAILSAFE;
    sm.failsafe_enter_ms = 3000;
    sm.last_good_throttle = 450;
    sm.fs_level_ms = 500;
    sm.fs_disarm_ms = 400;
    CHECK(sm_failsafe_throttle(&sm, 3550) == 0);

    // NaN attitude/gyro inputs can never slip through ordinary comparisons.
    sm.state = ST_ARMED;
    in.abs_roll_deg = NAN;
    CHECK(sm_update(&sm, 3600, &in, 450) == ST_DISARMED);
    CHECK((sm.arm_block_flags & ARM_NOT_LEVEL) != 0);
    return 0;
}

static uint32_t s_fake_us = 0;
static uint32_t s_fast_runs = 0;
static uint32_t s_slow_runs = 0;
static uint32_t fake_clock(void) { return s_fake_us; }
static void fast_slot(float /*dt*/, uint32_t /*now*/) { s_fast_runs++; s_fake_us += 120; }
static void slow_slot(float /*dt*/, uint32_t /*now*/) { s_slow_runs++; s_fake_us += 50; }

static int test_scheduler(void) {
    scheduler_t sch;
    s_fake_us = 0;
    s_fast_runs = s_slow_runs = 0;
    sched_init(&sch, fake_clock);
    sched_add_slot(&sch, "fast_1khz", 1000, fast_slot);
    sched_add_slot(&sch, "slow_100hz", 100, slow_slot);

    while (s_fake_us < 100000u) {
        s_fake_us += 200u;
        sched_run(&sch);
    }
    CHECK(s_fast_runs >= 95 && s_fast_runs <= 105);
    CHECK(s_slow_runs >= 9 && s_slow_runs <= 11);
    CHECK(sch.slots[0].max_exec_us == 120u);
    return 0;
}

static int test_nan_inf_and_null_safety(void) {
    // 1. PT1 & Notch NULL / NaN / Inf resilience
    CHECK(pt1_update(NULL, 1.0f) == 0.0f);
    CHECK(notch_update(NULL, 1.0f) == 0.0f);

    pt1_t lpf;
    pt1_init(&lpf, 50.0f, 0.001f);
    float good_lpf = pt1_update(&lpf, 10.0f);
    CHECK(isfinite(good_lpf) && good_lpf > 0.0f);
    CHECK(pt1_update(&lpf, NAN) == good_lpf);
    CHECK(pt1_update(&lpf, INFINITY) == good_lpf);
    CHECK(isfinite(pt1_update(&lpf, 10.0f)));

    biquad_notch_t notch;
    notch_init(&notch, 120.0f, 30.0f, 1000.0f);
    float good_notch = notch_update(&notch, 5.0f);
    CHECK(isfinite(good_notch));
    CHECK(notch_update(&notch, NAN) == good_notch);
    CHECK(notch_update(&notch, -INFINITY) == good_notch);
    CHECK(isfinite(notch_update(&notch, 5.0f)));

    // 2. PID NaN / Inf input does not poison integrator or output
    fc_pid_t pid;
    pid_init(&pid, 1.5f, 0.5f, 0.02f, 50.0f, 200.0f, 50.0f, 0.001f);
    float out_ok = pid_update(&pid, 10.0f, 0.0f, 0.001f);
    float saved_i = pid.i;
    CHECK(isfinite(out_ok) && out_ok > 0.0f);
    CHECK(pid_update(&pid, NAN, 0.0f, 0.001f) == 0.0f);
    CHECK(pid_update(&pid, 10.0f, INFINITY, 0.001f) == 0.0f);
    CHECK(pid_update(&pid, 10.0f, 0.0f, NAN) == 0.0f);
    CHECK(isfinite(pid.i) && pid.i == saved_i);
    CHECK(isfinite(pid_update(&pid, 10.0f, 0.0f, 0.001f)));

    // 3. Mahony AHRS NaN / Inf / NULL resilience
    mahony_euler(NULL, NULL, NULL, NULL);
    mahony_t ah;
    mahony_init(&ah, 2.0f, 0.05f);
    mahony_align_accel(&ah, NAN, 0.0f, 1.0f);
    CHECK(isfinite(ah.q0) && fabsf(ah.q0 - 1.0f) < 1e-5f);

    mahony_align_accel(&ah, 0.0f, 0.0f, 1.0f);
    mahony_update(&ah, NAN, 0.0f, 0.0f, 0.0f, 0.0f, 1.0f, 0.001f, true);
    CHECK(isfinite(ah.q0) && isfinite(ah.q1) && isfinite(ah.q2) && isfinite(ah.q3));
    mahony_update(&ah, 0.0f, 0.0f, 0.0f, NAN, 0.0f, 1.0f, 0.001f, true);
    CHECK(isfinite(ah.q0) && isfinite(ah.q1));

    attitude_t att = {0.0f, 0.0f, 0.0f, NAN, 0.0f, 0.0f};
    CHECK(!attitude_is_level(&att, 15.0f));
    return 0;
}

int main(void) {
    if (test_protocol_and_crc() != 0) return 1;
    if (test_params_persistence_and_bounds() != 0) return 1;
    if (test_filters_and_deadband() != 0) return 1;
    if (test_mahony_attitude() != 0) return 1;
    if (test_pid_and_closed_loop_mixer_signs() != 0) return 1;
    if (test_state_machine_and_failsafe_ladder() != 0) return 1;
    if (test_scheduler() != 0) return 1;
    if (test_nan_inf_and_null_safety() != 0) return 1;
    printf("ALL 8 FLIGHT-CORE TEST SUITES PASSED!\n");
    return 0;
}
