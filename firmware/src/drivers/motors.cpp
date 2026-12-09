#include "motors.h"
#include <Arduino.h>

// Software PWM on the standard Arduino core (analogWrite) runs from a timer and
// glitches when WiFi preempts the CPU (plan §1.1 / risk #1). v1 uses analogWrite
// at PWM_KHZ and leaves the pin mapping ready for the I2S-DMA driver drop-in:
// only this file must change (M1 gate tests the swap under UDP load).
extern "C" int analogWriteRange(int);
extern "C" int analogWriteFreq(int);

static int   s_pins[MOT_COUNT];
static int16_t s_trim[MOT_COUNT];

bool motors_init(const int pins[MOT_COUNT]) {
    analogWriteFreq(ESP8266_MPFC_PWM_KHZ * 1000);
    analogWriteRange(MOT_MAX);
    for (int i = 0; i < MOT_COUNT; i++) {
        s_pins[i] = pins[i];
        pinMode(pins[i], OUTPUT);
        analogWrite(pins[i], 0); // gate low = motors off (10k pulldown also holds it)
    }
    for (int i = 0; i < MOT_COUNT; i++) s_trim[i] = 0;
    return true;
}

void motors_write(const uint16_t duty[MOT_COUNT]) {
    for (int i = 0; i < MOT_COUNT; i++) {
        int32_t d = (int32_t)duty[i] + s_trim[i];
        if (d < MOT_MIN) d = MOT_MIN;
        if (d > MOT_MAX) d = MOT_MAX;
        analogWrite(s_pins[i], d);
    }
}

void motors_off(void) {
    for (int i = 0; i < MOT_COUNT; i++) analogWrite(s_pins[i], 0);
}

void motors_set_trim(const int16_t trim[MOT_COUNT]) {
    for (int i = 0; i < MOT_COUNT; i++) s_trim[i] = trim[i];
}
