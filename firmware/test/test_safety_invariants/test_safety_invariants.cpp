// Standalone host-native regression suite for configuration safety invariants,
// overflow-free Quad-X mixing, and scheduler boundary guards.

#include <limits.h>
#include <math.h>
#include <stdio.h>

#include "../../src/config/params.h"
#include "../../src/control/mixer.h"
#include "../../src/sched/scheduler.h"

#define CHECK(cond)                                                            \
    do {                                                                       \
        if (!(cond)) {                                                         \
            fprintf(stderr, "FAIL [%s:%d]: %s\n", __FILE__, __LINE__, #cond);  \
            return 1;                                                          \
        }                                                                      \
    } while (0)

static uint32_t s_fake_us = 0;
static uint32_t fake_clock_us(void) { return s_fake_us; }
static void noop_task(float /*dt_s*/, uint32_t /*now_us*/) {}

static int test_params_cross_field_invariants(void) {
    params_defaults();

    // NULL CRC guard
    CHECK(params_compute_crc(NULL) == 0u);

    // Defaults: crit=3200 < warn=3400 <= arm_min=3500
    // Reject setting crit >= warn
    CHECK(!params_set_by_id(PARAM_BATT_CRIT_MV, 3400.0f));
    CHECK(!params_set_by_id(PARAM_BATT_CRIT_MV, 3500.0f));
    CHECK(g_params.batt_crit_mv == 3200u);

    // Reject setting warn <= crit or warn > arm_min
    CHECK(!params_set_by_id(PARAM_BATT_WARN_MV, 3200.0f));
    CHECK(!params_set_by_id(PARAM_BATT_WARN_MV, 3100.0f));
    CHECK(!params_set_by_id(PARAM_BATT_WARN_MV, 3600.0f));
    CHECK(g_params.batt_warn_mv == 3400u);

    // Reject setting arm_min < warn
    CHECK(!params_set_by_id(PARAM_BATT_ARM_MIN_MV, 3300.0f));
    CHECK(g_params.batt_arm_min_mv == 3500u);

    // Valid stepped updates preserve strict ordering
    CHECK(params_set_by_id(PARAM_BATT_ARM_MIN_MV, 3600.0f));
    CHECK(params_set_by_id(PARAM_BATT_WARN_MV, 3500.0f));
    CHECK(params_set_by_id(PARAM_BATT_CRIT_MV, 3300.0f));

    // Failsafe ordering: fs_hold_ms (200) < fs_disarm_ms (1500)
    CHECK(params_set_by_id(PARAM_FS_DISARM_MS, 700.0f));
    CHECK(!params_set_by_id(PARAM_FS_HOLD_MS, 700.0f));
    CHECK(!params_set_by_id(PARAM_FS_HOLD_MS, 800.0f));
    CHECK(params_set_by_id(PARAM_FS_HOLD_MS, 650.0f));
    CHECK(!params_set_by_id(PARAM_FS_DISARM_MS, 650.0f));
    CHECK(!params_set_by_id(PARAM_FS_DISARM_MS, 600.0f));
    CHECK(params_set_by_id(PARAM_FS_DISARM_MS, 1500.0f));

    // params_save refuses to persist corrupted in-memory state
    CHECK(params_save());
    g_params.kp_rate = NAN;
    CHECK(!params_save());
    g_params.kp_rate = 55.0f;
    g_params.batt_crit_mv = 3900u;
    g_params.batt_warn_mv = 3400u;
    CHECK(!params_save());

    // Previously saved valid state still loads cleanly
    CHECK(params_load());
    CHECK(g_params.batt_crit_mv == 3300u);
    CHECK(g_params.batt_warn_mv == 3500u);
    CHECK(g_params.batt_arm_min_mv == 3600u);
    return 0;
}

static int test_mixer_overflow_safety(void) {
    mixer_out_t out;

    // NULL output pointer must not crash
    mixer_compute(500, 10, 20, 30, true, NULL);

    // Extreme int32 inputs (including INT32_MIN yaw & huge roll/pitch) must
    // execute with zero signed-overflow UB and keep all outputs in [0, MOT_MAX].
    mixer_compute(500, INT32_MAX, INT32_MIN, INT32_MIN, true, &out);
    for (int i = 0; i < MPFC_MOTORS; i++) {
        CHECK(out.m[i] <= MOT_MAX);
    }

    mixer_compute(500, INT32_MIN, INT32_MAX, INT32_MAX, false, &out);
    for (int i = 0; i < MPFC_MOTORS; i++) {
        CHECK(out.m[i] <= MOT_MAX);
    }

    // Extreme yaw_desat with INT32_MIN yaw preserves roll priority without UB
    mixer_compute(500, 100, 0, INT32_MIN, true, &out);
    for (int i = 0; i < MPFC_MOTORS; i++) {
        CHECK(out.m[i] <= MOT_MAX);
    }
    int32_t left_avg  = ((int32_t)out.m[2] + (int32_t)out.m[3]) / 2;
    int32_t right_avg = ((int32_t)out.m[0] + (int32_t)out.m[1]) / 2;
    CHECK((left_avg - right_avg) == 200);
    return 0;
}

static int test_scheduler_guards(void) {
    // NULL scheduler init must not crash
    sched_init(NULL, fake_clock_us);

    scheduler_t sched;
    sched_init(&sched, fake_clock_us);

    // Reject zero rate and sub-microsecond rate (> 1 MHz -> period_us == 0)
    CHECK(sched_add_slot(&sched, "zero", 0u, noop_task) == -1);
    CHECK(sched_add_slot(&sched, "too_fast", 1000001u, noop_task) == -1);
    CHECK(sched_add_slot(&sched, "too_fast_max", UINT32_MAX, noop_task) == -1);
    CHECK(sched.count == 0u);

    // Boundary 1 MHz slot is valid with period_us == 1
    int idx = sched_add_slot(&sched, "max_valid", 1000000u, noop_task);
    CHECK(idx == 0);
    CHECK(sched.slots[0].period_us == 1u);
    return 0;
}

int main(void) {
    if (test_params_cross_field_invariants() != 0) return 1;
    if (test_mixer_overflow_safety() != 0) return 1;
    if (test_scheduler_guards() != 0) return 1;
    printf("ALL 3 SAFETY-INVARIANT TEST SUITES PASSED!\n");
    return 0;
}
