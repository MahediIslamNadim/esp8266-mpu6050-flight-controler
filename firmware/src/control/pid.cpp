#include "pid.h"

#include <math.h>

void pid_init(fc_pid_t *p, float kp, float ki, float kd,
              float i_limit, float out_limit,
              float d_lpf_hz, float nominal_dt) {
    if (!p) return;
    p->kp = isfinite(kp) ? kp : 0.0f;
    p->ki = isfinite(ki) ? ki : 0.0f;
    p->kd = isfinite(kd) ? kd : 0.0f;
    p->i = 0.0f;
    p->prev_meas = 0.0f;
    p->i_limit = (isfinite(i_limit) && i_limit >= 0.0f) ? i_limit : 0.0f;
    p->out_limit = (isfinite(out_limit) && out_limit >= 0.0f) ? out_limit : 0.0f;
    p->has_prev = false;
    pt1_init(&p->d_lpf, d_lpf_hz, nominal_dt);
}

void pid_set_gains(fc_pid_t *p, float kp, float ki, float kd) {
    if (!p) return;
    if (isfinite(kp)) p->kp = kp;
    if (isfinite(ki)) p->ki = ki;
    if (isfinite(kd)) p->kd = kd;
}

void pid_reset(fc_pid_t *p) {
    if (!p) return;
    p->i = 0.0f;
    p->prev_meas = 0.0f;
    p->has_prev = false;
    pt1_reset(&p->d_lpf, 0.0f);
}

float pid_update(fc_pid_t *p, float error, float measurement, float dt) {
    if (!p) return 0.0f;
    if (!isfinite(error) || !isfinite(measurement) || !isfinite(dt)) {
        return 0.0f;
    }
    if (dt <= 1e-6f) dt = 1e-3f;

    float p_term = p->kp * error;

    // Derivative on measurement (avoids setpoint-step kick) + PT1 smoothing
    float d_term = 0.0f;
    if (p->kd > 0.0f) {
        if (p->has_prev) {
            float raw_d = -(measurement - p->prev_meas) / dt;
            d_term = p->kd * pt1_update(&p->d_lpf, raw_d);
        }
    }
    p->prev_meas = measurement;
    p->has_prev = true;

    // Conditional anti-windup: freeze integrator if total output is already
    // saturated in the same direction as the current error.
    float pre_i_out = p_term + p->i + d_term;
    bool sat_pos = (pre_i_out >=  p->out_limit) && (error > 0.0f);
    bool sat_neg = (pre_i_out <= -p->out_limit) && (error < 0.0f);

    if (!sat_pos && !sat_neg && p->ki > 0.0f) {
        p->i += p->ki * error * dt;
        if (p->i >  p->i_limit) p->i =  p->i_limit;
        if (p->i < -p->i_limit) p->i = -p->i_limit;
    }

    float out = p_term + p->i + d_term;
    if (!isfinite(out)) return 0.0f;
    if (out >  p->out_limit) out =  p->out_limit;
    if (out < -p->out_limit) out = -p->out_limit;
    return out;
}
