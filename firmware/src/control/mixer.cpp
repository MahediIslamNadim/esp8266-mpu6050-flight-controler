#include "mixer.h"

void mixer_compute(int32_t throttle,
                   int32_t roll, int32_t pitch, int32_t yaw,
                   bool yaw_desat, mixer_out_t *out) {
    if (!out) return;

    if (throttle <= 0) {
        for (int i = 0; i < MPFC_MOTORS; i++) out->m[i] = 0;
        return;
    }
    if (throttle > MOT_MAX) throttle = MOT_MAX;

    if (!yaw_desat) {
        int32_t m[MPFC_MOTORS];
        m[0] = throttle - roll - pitch - yaw;  // M1 FR (CCW)
        m[1] = throttle - roll + pitch + yaw;  // M2 RR (CW)
        m[2] = throttle + roll + pitch - yaw;  // M3 RL (CCW)
        m[3] = throttle + roll - pitch + yaw;  // M4 FL (CW)
        for (int i = 0; i < MPFC_MOTORS; i++) {
            if (m[i] < MOT_MIN) m[i] = MOT_MIN;
            if (m[i] > MOT_MAX) m[i] = MOT_MAX;
            out->m[i] = (uint16_t)m[i];
        }
        return;
    }

    // Step 1: Mix throttle + roll + pitch first (attitude priority)
    int32_t rp[MPFC_MOTORS];
    rp[0] = throttle - roll - pitch;  // FR
    rp[1] = throttle - roll + pitch;  // RR
    rp[2] = throttle + roll + pitch;  // RL
    rp[3] = throttle + roll - pitch;  // FL

    int32_t lo = rp[0], hi = rp[0];
    for (int i = 1; i < MPFC_MOTORS; i++) {
        if (rp[i] < lo) lo = rp[i];
        if (rp[i] > hi) hi = rp[i];
    }

    int32_t span = hi - lo;
    if (span > MOT_MAX) {
        // Extreme roll+pitch demand exceeds full range: scale around midpoint
        for (int i = 0; i < MPFC_MOTORS; i++) {
            rp[i] = ((rp[i] - lo) * MOT_MAX) / span;
        }
    } else {
        if (lo < MOT_MIN) {
            int32_t shift = MOT_MIN - lo;
            for (int i = 0; i < MPFC_MOTORS; i++) rp[i] += shift;
        } else if (hi > MOT_MAX) {
            int32_t shift = hi - MOT_MAX;
            for (int i = 0; i < MPFC_MOTORS; i++) rp[i] -= shift;
        }
    }

    // Step 2: Limit yaw authority to remaining motor headroom so yaw never
    // saturates an actuator at the expense of roll/pitch stability.
    static const int32_t y_sign[MPFC_MOTORS] = {-1, +1, -1, +1};
    int32_t max_yaw_mag = (yaw >= 0) ? yaw : -yaw;
    int32_t dir = (yaw >= 0) ? 1 : -1;

    for (int i = 0; i < MPFC_MOTORS; i++) {
        int32_t eff = y_sign[i] * dir;  // +1 if motor increases, -1 if decreases
        int32_t headroom = (eff > 0) ? (MOT_MAX - rp[i]) : (rp[i] - MOT_MIN);
        if (headroom < 0) headroom = 0;
        if (headroom < max_yaw_mag) max_yaw_mag = headroom;
    }

    int32_t yaw_clamped = dir * max_yaw_mag;
    for (int i = 0; i < MPFC_MOTORS; i++) {
        int32_t final_m = rp[i] + y_sign[i] * yaw_clamped;
        if (final_m < MOT_MIN) final_m = MOT_MIN;
        if (final_m > MOT_MAX) final_m = MOT_MAX;
        out->m[i] = (uint16_t)final_m;
    }
}
