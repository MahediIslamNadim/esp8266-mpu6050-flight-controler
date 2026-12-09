// Cascade PID with conditional anti-windup, I-reset, and PT1-filtered
// derivative-on-measurement (RESEARCH §1.6, §1.8 risk #7).
#pragma once

#include <stdbool.h>
#include "filter.h"

typedef struct {
    float kp, ki, kd;
    float i;
    float prev_meas;
    float i_limit;
    float out_limit;
    pt1_t d_lpf;
    bool  has_prev;
} fc_pid_t;

void  pid_init(fc_pid_t *p, float kp, float ki, float kd,
               float i_limit, float out_limit,
               float d_lpf_hz = 0.0f, float nominal_dt = 0.001f);
void  pid_set_gains(fc_pid_t *p, float kp, float ki, float kd);
void  pid_reset(fc_pid_t *p);  // Call when disarmed / arming transition
float pid_update(fc_pid_t *p, float error, float measurement, float dt);
