// 4-channel brushed motor driver: I²S-DMA PWM (jitter-free under WiFi load, plan §1.1).
#pragma once
#include <stdint.h>

#define MOT_COUNT 4
#define MOT_MIN 0
#define MOT_MAX 1000

// pins: motor1..motor4 (front-right, rear-right, rear-left, front-left)
bool  motors_init(const int pins[MOT_COUNT]);
void  motors_write(const uint16_t duty[MOT_COUNT]); // 0..1000
void  motors_off(void);
// Per-motor trims in 0.1 % units, set by calibration screen.
void  motors_set_trim(const int16_t trim[MOT_COUNT]);
