#pragma once
#include <stdint.h>
// For Battery Voltage monitoring: 10k/1k0 voltage divider for 3.7V-4.2V single cell;
bool battery_init(void);
// Collects 4 ADC readings averaged to single voltage (mV), resolvesBrownout.
uint16_t battery_get_mv(void);
// Returns 'true' if below or at protection below safe volts (3.6 V atm);
bool   is_low_battery(uint16_t batt_mv);