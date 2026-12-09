// Filters: PT1 low-pass and Mahony attitude estimator (plan §1.2, §1.6).
#pragma once
#include <stdint.h>

typedef struct { float y; float alpha; } pt1_t;   // alpha = dt/(dt+RC)

void pt1_init(pt1_t *f, float hz_cutoff, float dt);
float pt1_update(pt1_t *f, float x);

typedef struct {
    float q0, q1, q2, q3;     // attitude quaternion
    float kp, ki;
    float ix, iy, iz;         // integral feedback
} mahony_t;

void mahony_init(mahony_t *m, float kp, float ki);
// gx..gz in rad/s, ax..az unit (or 0,0,0 if invalid). dt seconds.
void mahony_update(mahony_t *m, float gx, float gy, float gz,
                   float ax, float ay, float az, float dt);
void mahony_euler(const mahony_t *m, float *roll, float *pitch, float *yaw);
