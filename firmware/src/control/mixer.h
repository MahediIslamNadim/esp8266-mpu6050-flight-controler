// Quad-X mixer in right-handed Body FLU coordinates (X=Forward, Y=Left, Z=Up)
// with attitude-priority desaturation and Crazyflie-style yaw headroom limiting.
#pragma once

#include <stdbool.h>
#include <stdint.h>

#define MPFC_MOTORS 4
#define MOT_MIN     0
#define MOT_MAX     1000

// Motor order (Props-In Quad-X):
//   m[0] = M1 Front-Right (CCW prop)
//   m[1] = M2 Rear-Right  (CW prop)
//   m[2] = M3 Rear-Left   (CCW prop)
//   m[3] = M4 Front-Left  (CW prop)
typedef struct {
    uint16_t m[MPFC_MOTORS];  // Final demand 0..1000
} mixer_out_t;

void mixer_compute(int32_t throttle,
                   int32_t roll, int32_t pitch, int32_t yaw,
                   bool yaw_desat, mixer_out_t *out);
