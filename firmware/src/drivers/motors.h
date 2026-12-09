// 4-channel coreless brushed MOSFET driver using ESP8266 cycle-locked Timer1
// phase-staggered waveform generator (0/90/180/270 deg phase offsets).
#pragma once

#include <stdbool.h>
#include <stdint.h>

#define MOT_COUNT 4
#define MOT_MIN   0
#define MOT_MAX   1000

// Drive MOSFET gates LOW immediately at boot before WiFi/I2C init.
void motors_preinit_safe(const int pins[MOT_COUNT]);

bool motors_init(const int pins[MOT_COUNT], uint16_t deadband = 55);
void motors_write(const uint16_t demand[MOT_COUNT]);
void motors_off(void);

void motors_set_trim(const int16_t trim[MOT_COUNT]);
void motors_set_deadband(uint16_t deadband);
void motors_set_cap(uint16_t max_duty);
void motors_get_applied(uint16_t out_duty[MOT_COUNT]);
