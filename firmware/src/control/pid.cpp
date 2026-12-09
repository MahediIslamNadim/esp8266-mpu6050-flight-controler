#include "pid.h"

void pid_init(pid_t *p, float kp, float ki, float kd, float i_limit, float out_limit) {
    p->kp = kp; p->ki = ki; p->kd = kd;
    p->i = 0; p->prev_meas = 0; p->prev_ff = 0;
    p->i_limit = i_limit; p->out_limit = out_limit;
}

void pid_reset(pid_t *p) { p->i = 0; p->prev_meas = 0; }

float pid_update(pid_t *p, float error, float measurement, float dt) {
    if (dt <= 0) dt = 1e-3f;
    float out = p->kp * error;

    // Anti-windup: only integrate while output not saturated in the same direction.
    float candidate = p->i + p->ki * error * dt;
    if (candidate > p->i_limit) candidate = p->i_limit;
    if (candidate < -p->i_limit) candidate = -p->i_limit;
    if ((error > 0 && p->i >= p->i_limit) || (error < 0 && p->i <= -p->i_limit)) {
        // saturated: keep previous I
    } else {
        p->i = candidate;
    }
    out += p->i;

    if (p->kd > 0) {   // derivative on measurement (noise-robust vs D on error)
        float d = -(measurement - p->prev_meas) / dt;
        out += p->kd * d;
    }
    p->prev_meas = measurement;

    if (out >  p->out_limit) out =  p->out_limit;
    if (out < -p->out_limit) out = -p->out_limit;
    return out;
}
