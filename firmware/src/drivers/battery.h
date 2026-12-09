// 1S LiPo ADC battery monitor (GPIO17/A0 resistor divider) with IIR filtering,
// hysteresis low-battery states, and pre-emptive brownout throttle limiting.
#pragma once

#include <stdbool.h>
#include <stdint.h>

typedef enum {
    BATT_STATE_OK   = 0,
    BATT_STATE_WARN = 1,
    BATT_STATE_CRIT = 2
} batt_state_t;

bool         battery_init(uint16_t adc_scale_mv = 4200,
                          uint16_t warn_mv = 3400,
                          uint16_t crit_mv = 3200);
void         battery_configure(uint16_t adc_scale_mv,
                               uint16_t warn_mv,
                               uint16_t crit_mv);
// Call from 100 Hz housekeeping; internally rate-limits analogRead(A0) to 20 Hz
// so ESP8266 WiFi/ESP-NOW RF calibration is never disrupted.
void         battery_update(uint32_t now_ms);
uint16_t     battery_get_mv(void);
batt_state_t battery_get_state(void);
bool         is_low_battery(uint16_t batt_mv);
// Returns 0.65..1.00 throttle multiplier to prevent 3.3V LDO brownout under sag.
float        battery_throttle_scale(void);
