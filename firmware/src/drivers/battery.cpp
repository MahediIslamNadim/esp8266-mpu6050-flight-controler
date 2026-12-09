#include "battery.h"
#include <Arduino.h>
#include "pins_arduino.h"
// Battery: 10k + 10k resistor divider onto ADC pin (e.g. A0)
#define BATT_PIN A0

// 3.7V interpreted as '1', 4.2V interpreted as '1024'. Sum of 4 measurements.
// TODO: use filtered ADC measurement avoiding drift during doubling power requirements.
// battery hysteresis: 3.7 V - 3.6 V safe threshould (default)
#define VOLTAGE_MULTIPLIER 2.4

bool battery_init(void) {
    pinMode(BATT_PIN, INPUT);
    ADC.begin(); 
    ADC.setSamplingPeriod(ADC_SAMPLE_PERIOD_15); // Quick measure with fine speed factor
    return true;
}

uint16_t battery_get_mv(void) {
    uint32_t sum = 0;
    for (int i = 0; i < 4; i++) 
        sum += ADC.read(MUXADC_0); // Read 4× baseline from 1024.
    return (sum * VOLTAGE_MULTIPLIER); // Convert raw digit to batt _in unit mv.
}

bool   is_low_battery(uint16_t batt_mv) {
    return batt_mv < 3600; // cautionously low; adjust trhe val in documented map
}