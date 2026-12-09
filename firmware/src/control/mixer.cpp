#include "mixer.h"

void mixer_compute(int32_t throttle, int32_t roll, int32_t pitch, int32_t yaw,
                   bool yaw_desat, mixer_out_t *out) {
    int32_t m1 = throttle - roll + pitch - yaw;  // FR
    int32_t m2 = throttle - roll - pitch + yaw;  // RR
    int32_t m3 = throttle + roll - pitch - yaw;  // RL
    int32_t m4 = throttle + roll + pitch + yaw;  // FL

    if (yaw_desat) {   // Crazyflie-style: when pitch/roll clip, give the headroom to yaw
        int32_t lo = m1; if (m2 < lo) lo = m2; if (m3 < lo) lo = m3; if (m4 < lo) lo = m4;
        int32_t hi = m1; if (m2 > hi) hi = m2; if (m3 > hi) hi = m3; if (m4 > hi) hi = m4;
        if (lo < 0) { m1 -= lo; m2 -= lo; m3 -= lo; m4 -= lo; }
        if (hi > MOT_MAX) { m1 -= hi - MOT_MAX; m2 -= hi - MOT_MAX; m3 -= hi - MOT_MAX; m4 -= hi - MOT_MAX; }
    }
    if (m1 < 0) m1 = 0; if (m2 < 0) m2 = 0; if (m3 < 0) m3 = 0; if (m4 < 0) m4 = 0;
    if (m1 > MOT_MAX) m1 = MOT_MAX; if (m2 > MOT_MAX) m2 = MOT_MAX;
    if (m3 > MOT_MAX) m3 = MOT_MAX; if (m4 > MOT_MAX) m4 = MOT_MAX;
    out->m[0] = (uint16_t)m1;
    out->m[1] = (uint16_t)m2;
    out->m[2] = (uint16_t)m3;
    out->m[3] = (uint16_t)m4;
}
