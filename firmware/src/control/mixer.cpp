#include "mixer.h"

#include <stdint.h>

void mixer_compute(int32_t throttle,
                   int32_t roll, int32_t pitch, int32_t yaw,
                   bool yaw_desat, mixer_out_t *out) {
    if (!out) return;

    if (throttle <= 0) {
        for (int i = 0; i < MPFC_MOTORS; i++) out->m[i] = 0;
        return;
    }
    if (throttle > MOT_MAX) throttle = MOT_MAX;

    const int64_t t = (int64_t)throttle;
    const int64_t r = (int64_t)roll;
    const int64_t p = (int64_t)pitch;
    const int64_t y = (int64_t)yaw;

    if (!yaw_desat) {
        int64_t m[MPFC_MOTORS];
        m[0] = t - r - p - y;  // M1 FR (CCW)
        m[1] = t - r + p + y;  // M2 RR (CW)
        m[2] = t + r + p - y;  // M3 RL (CCW)
        m[3] = t + r - p + y;  // M4 FL (CW)
        for (int i = 0; i < MPFC_MOTORS; i++) {
            if (m[i] < MOT_MIN) m[i] = MOT_MIN;
            if (m[i] > MOT_MAX) m[i] = MOT_MAX;
            out->m[i] = (uint16_t)m[i];
        }
        return;
    }

    // Step 1: Mix throttle + roll + pitch first (attitude priority)
    int64_t rp[MPFC_MOTORS];
    rp[0] = t - r - p;  // FR
    rp[1] = t - r + p;  // RR
    rp[2] = t + r + p;  // RL
    rp[3] = t + r - p;  // FL

    int64_t lo = rp[0], hi = rp[0];
    for (int i = 1; i < MPFC_MOTORS; i++) {
        if (rp[i] < lo) lo = rp[i];
        if (rp[i] > hi) hi = rp[i];
    }

    int64_t span = hi - lo;
    if (span > MOT_MAX) {
        // Extreme roll+pitch demand exceeds full range: scale around midpoint
        for (int i = 0; i < MPFC_MOTORS; i++) {
            rp[i] = ((rp[i] - lo) * (int64_t)MOT_MAX) / span;
        }
    } else {
        if (lo < MOT_MIN) {
            int64_t shift = (int64_t)MOT_MIN - lo;
            for (int i = 0; i < MPFC_MOTORS; i++) rp[i] += shift;
        } else if (hi > MOT_MAX) {
            int64_t shift = hi - (int64_t)MOT_MAX;
            for (int i = 0; i < MPFC_MOTORS; i++) rp[i] -= shift;
        }
    }

    // Step 2: Limit yaw authority to remaining motor headroom so yaw never
    // saturates an actuator at the expense of roll/pitch stability.
    static const int64_t y_sign[MPFC_MOTORS] = {-1, +1, -1, +1};
    int64_t max_yaw_mag = (y >= 0) ? y : -y;
    int64_t dir = (y >= 0) ? 1 : -1;

    for (int i = 0; i < MPFC_MOTORS; i++) {
        int64_t eff = y_sign[i] * dir;  // +1 if motor increases, -1 if decreases
        int64_t headroom = (eff > 0) ? ((int64_t)MOT_MAX - rp[i]) : (rp[i] - (int64_t)MOT_MIN);
        if (headroom < 0) headroom = 0;
        if (headroom < max_yaw_mag) max_yaw_mag = headroom;
    }

    int64_t yaw_clamped = dir * max_yaw_mag;
    for (int i = 0; i < MPFC_MOTORS; i++) {
        int64_t final_m = rp[i] + y_sign[i] * yaw_clamped;
        if (final_m < MOT_MIN) final_m = MOT_MIN;
        if (final_m > MOT_MAX) final_m = MOT_MAX;
        out->m[i] = (uint16_t)final_m;
    }
}
