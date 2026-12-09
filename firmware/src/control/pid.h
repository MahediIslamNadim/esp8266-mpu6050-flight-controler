// Cascade PID with I-reset and derivative-on-measurement (plan §1.6, M2).
#pragma once

typedef struct {
    float kp, ki, kd;
    float i, prev_meas, prev_ff;
    float i_limit, out_limit;
} pid_t;

void pid_init(pid_t *p, float kp, float ki, float kd, float i_limit, float out_limit);
// error = setpoint - measurement. dt in seconds.
float pid_update(pid_t *p, float error, float measurement, float dt);
void  pid_reset(pid_t *p);   // call on arm/disarm
