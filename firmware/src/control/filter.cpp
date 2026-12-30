#include "filter.h"

#include <math.h>
#include <string.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

void pt1_set_cutoff(pt1_t *f, float hz_cutoff, float dt) {
    if (!f) return;
    if (!isfinite(hz_cutoff) || !isfinite(dt) || hz_cutoff <= 0.0f || dt <= 0.0f) {
        f->alpha = 1.0f;
        return;
    }
    float rc = 1.0f / (2.0f * (float)M_PI * hz_cutoff);
    f->alpha = dt / (dt + rc);
}

void pt1_init(pt1_t *f, float hz_cutoff, float dt) {
    if (!f) return;
    f->y = 0.0f;
    pt1_set_cutoff(f, hz_cutoff, dt);
}

void pt1_reset(pt1_t *f, float val) {
    if (f) f->y = isfinite(val) ? val : 0.0f;
}

float pt1_update(pt1_t *f, float x) {
    if (!f) return 0.0f;
    if (!isfinite(x)) return f->y;
    f->y += f->alpha * (x - f->y);
    return f->y;
}

void notch_init(biquad_notch_t *n, float center_hz, float bandwidth_hz, float sample_hz) {
    if (!n) return;
    memset(n, 0, sizeof(*n));
    if (!isfinite(center_hz) || !isfinite(bandwidth_hz) || !isfinite(sample_hz) ||
        center_hz <= 0.0f || bandwidth_hz <= 0.0f || sample_hz <= 0.0f ||
        center_hz >= 0.45f * sample_hz) {
        n->bypass = true;
        n->b0 = 1.0f;
        return;
    }

    float omega = 2.0f * (float)M_PI * center_hz / sample_hz;
    float sn = sinf(omega);
    float cs = cosf(omega);
    float q = center_hz / bandwidth_hz;
    if (q < 0.2f) q = 0.2f;
    float alpha = sn / (2.0f * q);
    float a0_inv = 1.0f / (1.0f + alpha);

    n->b0 = 1.0f * a0_inv;
    n->b1 = (-2.0f * cs) * a0_inv;
    n->b2 = 1.0f * a0_inv;
    n->a1 = (-2.0f * cs) * a0_inv;
    n->a2 = (1.0f - alpha) * a0_inv;
    n->bypass = false;
}

void notch_reset(biquad_notch_t *n) {
    if (!n) return;
    n->x1 = n->x2 = 0.0f;
    n->y1 = n->y2 = 0.0f;
}

float notch_update(biquad_notch_t *n, float x) {
    if (!n) return 0.0f;
    if (!isfinite(x)) return n->y1;
    if (n->bypass) return x;
    float y = n->b0 * x + n->b1 * n->x1 + n->b2 * n->x2
            - n->a1 * n->y1 - n->a2 * n->y2;
    if (!isfinite(y)) return n->y1;
    n->x2 = n->x1;
    n->x1 = x;
    n->y2 = n->y1;
    n->y1 = y;
    return y;
}

int16_t apply_deadband_rc(int16_t centered, int16_t deadband) {
    if (deadband <= 0) return centered;
    if (centered > deadband) return (int16_t)(centered - deadband);
    if (centered < -deadband) return (int16_t)(centered + deadband);
    return 0;
}

uint16_t motor_deadband_comp(uint16_t demand, uint16_t idle_min, uint16_t max_out) {
    if (demand == 0 || max_out == 0) return 0;
    if (demand >= max_out) return max_out;
    if (idle_min >= max_out) return max_out;
    uint32_t span = (uint32_t)(max_out - idle_min);
    uint32_t mapped = (uint32_t)idle_min + ((uint32_t)demand * span + (max_out / 2u)) / max_out;
    return (mapped > max_out) ? max_out : (uint16_t)mapped;
}
