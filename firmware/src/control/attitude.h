// Mahony 6-DOF attitude estimator in right-handed Body FLU frame
// (X = Forward, Y = Left, Z = Up; stationary level accel = [0, 0, +1g]).
#pragma once

#include <stdbool.h>
#include <stdint.h>

typedef struct {
    float q0, q1, q2, q3;  // Unit quaternion (body -> world)
    float kp, ki;          // Proportional & integral gyro-bias gains
    float ix, iy, iz;      // Accumulated integral error (rad/s)
} mahony_t;

typedef struct {
    float roll_rad;
    float pitch_rad;
    float yaw_rad;
    float roll_deg;
    float pitch_deg;
    float yaw_deg;
} attitude_t;

void mahony_init(mahony_t *m, float kp, float ki);
void mahony_reset(mahony_t *m);
void mahony_align_accel(mahony_t *m, float ax, float ay, float az);

// gx..gz in rad/s; ax..az in g (or raw LSB — normalized internally when valid).
// If accel_in_g is true, gravity correction is gated to [0.4g .. 1.8g] so linear
// punch-out acceleration does not corrupt the attitude horizon.
void mahony_update(mahony_t *m,
                   float gx, float gy, float gz,
                   float ax, float ay, float az,
                   float dt, bool accel_in_g = false);

void mahony_euler(const mahony_t *m, float *roll_rad, float *pitch_rad, float *yaw_rad);
void mahony_get_attitude(const mahony_t *m, attitude_t *out);
bool attitude_is_level(const attitude_t *att, float max_tilt_deg);
