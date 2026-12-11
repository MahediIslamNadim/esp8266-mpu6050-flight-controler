#include "state_machine.h"

#include <math.h>
#include <string.h>

void sm_init(fc_sm_t *s, uint16_t fs_level_ms, uint16_t fs_disarm_ms) {
    if (!s) return;
    memset(s, 0, sizeof(*s));
    s->state = ST_DISARMED;
    s->fs_level_ms = (fs_level_ms > 0) ? fs_level_ms : FS_DEFAULT_LEVEL_MS;
    s->fs_disarm_ms = (fs_disarm_ms > s->fs_level_ms) ? fs_disarm_ms : FS_DEFAULT_DISARM_MS;
    s->saw_switch_off = false;
    s->arm_block_flags = ARM_NO_LINK | ARM_SWITCH_LATCHED;
}

void sm_on_link_packet(fc_sm_t *s, uint32_t now_ms) {
    if (!s) return;
    s->last_link_ms = now_ms;
    if (s->state == ST_FAILSAFE) {
        // Link recovered during failsafe: disarm and require deliberate re-arm
        s->state = ST_DISARMED;
        s->saw_switch_off = false;
    }
}

void sm_force_disarm(fc_sm_t *s) {
    if (!s) return;
    s->state = ST_DISARMED;
    s->saw_switch_off = false;
}

bool sm_arm_checks_ok(bool link_ok, bool gyro_calm, bool level, bool batt_ok) {
    return link_ok && gyro_calm && level && batt_ok;
}

uint8_t sm_eval_arm_checks(const fc_sm_t *s, const sm_inputs_t *in) {
    if (!s || !in) return 0xFFu;
    uint8_t flags = ARM_OK;
    if (!in->link_ok)                                flags |= ARM_NO_LINK;
    if (!in->imu_ok)                                 flags |= ARM_IMU_FAULT;
    if (!in->imu_calibrated)                         flags |= ARM_CAL_REQUIRED;
    if (in->throttle_ch > ARM_MAX_THROTTLE_CH)       flags |= ARM_THROTTLE_HIGH;
    if (!isfinite(in->abs_roll_deg) || !isfinite(in->abs_pitch_deg) ||
        in->abs_roll_deg > ARM_MAX_TILT_DEG ||
        in->abs_pitch_deg > ARM_MAX_TILT_DEG)        flags |= ARM_NOT_LEVEL;
    if (!isfinite(in->gyro_norm_dps) ||
        in->gyro_norm_dps > ARM_MAX_GYRO_DPS)        flags |= ARM_GYRO_MOVING;
    if (in->batt_mv < in->batt_arm_min_mv)           flags |= ARM_LOW_BATT;
    if (!s->saw_switch_off)                          flags |= ARM_SWITCH_LATCHED;
    return flags;
}

fc_state_t sm_update(fc_sm_t *s, uint32_t now_ms, const sm_inputs_t *in,
                     uint16_t current_throttle_0_1000) {
    if (!s || !in) return ST_DISARMED;

    // Immediate safety kill on IMU failure or a non-finite estimator input.
    // Comparisons with NaN are false, so finite checks must be explicit.
    if (!in->imu_ok || !isfinite(in->abs_roll_deg) ||
        !isfinite(in->abs_pitch_deg) || !isfinite(in->gyro_norm_dps)) {
        sm_force_disarm(s);
        s->arm_block_flags = sm_eval_arm_checks(s, in);
        return s->state;
    }

    if (s->state == ST_DISARMED) {
        if (in->link_ok && !in->arm_switch) {
            s->saw_switch_off = true;
        }
        s->arm_block_flags = sm_eval_arm_checks(s, in);
        if (in->arm_switch && s->arm_block_flags == ARM_OK) {
            s->state = ST_ARMED;
            s->last_good_throttle = 0;
        }
    } else if (s->state == ST_ARMED) {
        s->arm_block_flags = ARM_OK;
        if (!in->link_ok) {
            s->state = ST_FAILSAFE;
            s->failsafe_enter_ms = now_ms;
            // Cap held hover throttle to safe 55% so punch-out loss never climbs
            uint16_t hold_thr = current_throttle_0_1000;
            if (hold_thr > 550u) hold_thr = 550u;
            s->last_good_throttle = hold_thr;
        } else if (!in->arm_switch) {
            s->state = ST_DISARMED;
            s->saw_switch_off = true;
        } else {
            s->last_good_throttle = current_throttle_0_1000;
        }
    } else if (s->state == ST_FAILSAFE) {
        uint32_t elapsed = now_ms - s->failsafe_enter_ms;
        if (elapsed >= s->fs_disarm_ms) {
            s->state = ST_DISARMED;
            s->saw_switch_off = false;
        }
    }

    return s->state;
}

uint16_t sm_failsafe_throttle(const fc_sm_t *s, uint32_t now_ms) {
    if (!s || s->state != ST_FAILSAFE) return 0;
    uint32_t elapsed = now_ms - s->failsafe_enter_ms;
    if (elapsed >= s->fs_disarm_ms) return 0;

    uint16_t start_thr = s->last_good_throttle;
    if (start_thr < 150u) return 0;  // Already near idle on ground: cut cleanly

    // Stage 1 (0 .. fs_level_ms): hold level at captured safe hover throttle
    if (elapsed <= s->fs_level_ms) {
        return start_thr;
    }

    // Stage 2 (fs_level_ms .. fs_disarm_ms): smooth linear decay to gentle touchdown
    const uint16_t end_thr = 180u;
    if (start_thr <= end_thr) return start_thr;
    if (s->fs_disarm_ms <= s->fs_level_ms) return end_thr;

    uint32_t ramp_span = (uint32_t)(s->fs_disarm_ms - s->fs_level_ms);
    if (ramp_span == 0) return end_thr;
    uint32_t ramp_pos = elapsed - s->fs_level_ms;
    uint32_t drop = ((uint32_t)(start_thr - end_thr) * ramp_pos) / ramp_span;
    return (uint16_t)(start_thr - drop);
}
