// Non-blocking status LED pattern generator (GPIO16 by default, active-low).
#pragma once

#include <stdbool.h>
#include <stdint.h>

typedef enum {
    LED_PAT_BOOT_CAL = 0,       // Double-blink during gyro self-calibration
    LED_PAT_DISARMED_READY,     // Slow 1 Hz heartbeat (ready to arm)
    LED_PAT_DISARMED_BLOCKED,   // Short double blip every 1s (arm check blocked)
    LED_PAT_ARMED,              // Solid ON
    LED_PAT_LOW_BATT,           // Fast 5 Hz warning strobe
    LED_PAT_FAILSAFE,           // Rapid 10 Hz alert blink
    LED_PAT_FAULT               // Continuous SOS / hard sensor fault
} led_pattern_t;

void led_init(int pin = 16, bool active_low = true);
void led_set_pattern(led_pattern_t pat);
void led_update(uint32_t now_ms);
