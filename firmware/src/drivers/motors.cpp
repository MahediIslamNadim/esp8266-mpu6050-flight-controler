#include "motors.h"

#include <Arduino.h>
#include <core_esp8266_waveform.h>
#include "../control/filter.h"

#ifndef ESP8266_MPFC_PWM_KHZ
#define ESP8266_MPFC_PWM_KHZ 8
#endif

static int      s_pins[MOT_COUNT]    = {12, 13, 14, 15};
static int16_t  s_trim[MOT_COUNT]    = {0, 0, 0, 0};
static uint16_t s_applied[MOT_COUNT] = {0, 0, 0, 0};
static uint16_t s_deadband           = 55;
static uint16_t s_duty_cap           = MOT_MAX;
static uint32_t s_period_ccys        = 20000;  // Recalculated from CPU freq in init

void motors_preinit_safe(const int pins[MOT_COUNT]) {
    for (int i = 0; i < MOT_COUNT; i++) {
        s_pins[i] = pins[i];
        pinMode(pins[i], OUTPUT);
        digitalWrite(pins[i], LOW);
    }
}

bool motors_init(const int pins[MOT_COUNT], uint16_t deadband) {
    motors_preinit_safe(pins);
    s_deadband = (deadband <= 150u) ? deadband : 150u;
    s_duty_cap = MOT_MAX;

    uint32_t cpu_mhz = (uint32_t)ESP.getCpuFreqMHz();
    if (cpu_mhz == 0) cpu_mhz = 160u;
    s_period_ccys = (cpu_mhz * 1000u) / (uint32_t)ESP8266_MPFC_PWM_KHZ;

    for (int i = 0; i < MOT_COUNT; i++) {
        s_trim[i] = 0;
        s_applied[i] = 0;
        stopWaveform((uint8_t)s_pins[i]);
        digitalWrite(s_pins[i], LOW);
    }
    return true;
}

void motors_write(const uint16_t demand[MOT_COUNT]) {
    if (!demand) return;

    uint16_t target[MOT_COUNT];
    int ref_idx = -1;
    for (int i = 0; i < MOT_COUNT; i++) {
        uint16_t d = demand[i];
        if (d > MOT_MAX) d = MOT_MAX;

        uint16_t out = 0;
        if (d > 0) {
            // Static friction + MOSFET gate threshold deadband compensation
            out = motor_deadband_comp(d, s_deadband, MOT_MAX);
            int32_t trimmed = (int32_t)out + (int32_t)s_trim[i];
            if (trimmed < 1) trimmed = 1;
            if (trimmed > (int32_t)s_duty_cap) trimmed = (int32_t)s_duty_cap;
            out = (uint16_t)trimmed;
        }
        target[i] = out;
        // First motor running an active PWM waveform (0 < out < MOT_MAX) anchors phase
        if (ref_idx < 0 && out > 0 && out < MOT_MAX) {
            ref_idx = i;
        }
    }

    const uint32_t min_pulse_ccys = 160u;  // >= 1 us @ 160 MHz for Timer1 ISR safety

    for (int i = 0; i < MOT_COUNT; i++) {
        uint16_t out = target[i];
        if (out == s_applied[i]) {
            continue;
        }
        s_applied[i] = out;

        if (out == 0) {
            stopWaveform((uint8_t)s_pins[i]);
            digitalWrite(s_pins[i], LOW);
        } else if (out >= MOT_MAX) {
            // 100% duty: drive gate solid HIGH (low_ccys == 0 is invalid for waveform ISR)
            stopWaveform((uint8_t)s_pins[i]);
            digitalWrite(s_pins[i], HIGH);
        } else {
            uint32_t high_ccys = (s_period_ccys * (uint32_t)out) / MOT_MAX;
            if (high_ccys < min_pulse_ccys) high_ccys = min_pulse_ccys;
            if (high_ccys > s_period_ccys - min_pulse_ccys) {
                high_ccys = s_period_ccys - min_pulse_ccys;
            }
            uint32_t low_ccys = s_period_ccys - high_ccys;

            // Stagger motor turn-on edges by 0/90/180/270 deg relative to active anchor
            int8_t   align_pin  = (ref_idx >= 0 && i != ref_idx) ? (int8_t)s_pins[ref_idx] : -1;
            uint32_t phase_ccys = (align_pin >= 0)
                                  ? ((s_period_ccys * (uint32_t)(i - ref_idx)) / MOT_COUNT)
                                  : 0u;
            startWaveformClockCycles((uint8_t)s_pins[i],
                                     high_ccys, low_ccys, 0,
                                     align_pin, phase_ccys, true);
        }
    }
}

void motors_off(void) {
    for (int i = 0; i < MOT_COUNT; i++) {
        s_applied[i] = 0;
        stopWaveform((uint8_t)s_pins[i]);
        digitalWrite(s_pins[i], LOW);
    }
}

void motors_set_trim(const int16_t trim[MOT_COUNT]) {
    if (!trim) return;
    for (int i = 0; i < MOT_COUNT; i++) {
        int16_t t = trim[i];
        if (t < -100) t = -100;
        if (t >  100) t =  100;
        s_trim[i] = t;
    }
}

void motors_set_deadband(uint16_t deadband) {
    s_deadband = (deadband <= 150u) ? deadband : 150u;
}

void motors_set_cap(uint16_t max_duty) {
    s_duty_cap = (max_duty > MOT_MAX) ? MOT_MAX : max_duty;
}

void motors_get_applied(uint16_t out_duty[MOT_COUNT]) {
    if (!out_duty) return;
    for (int i = 0; i < MOT_COUNT; i++) out_duty[i] = s_applied[i];
}
