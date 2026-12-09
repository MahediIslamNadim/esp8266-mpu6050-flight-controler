// X-quad mixer + saturation handling (plan §1.6).
#pragma once
#include <stdint.h>

#define MOT_MAX 1000

#define MPFC_MOTORS 4

// Motor order: 1 front-right (CCW prop), 2 rear-right (CW), 3 rear-left (CCW),
// 4 front-left (CW). throttle 0..1000; pitch/roll/yaw output -500..500.
typedef struct {
    uint16_t m[MPFC_MOTORS];   // final duty 0..1000
} mixer_out_t;

void mixer_compute(int32_t throttle, int32_t roll, int32_t pitch, int32_t yaw,
                   bool yaw_desat, mixer_out_t *out);
