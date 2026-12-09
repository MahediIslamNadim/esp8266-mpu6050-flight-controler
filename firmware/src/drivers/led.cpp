#include "led.h"

#include <Arduino.h>

static int           s_pin        = 16;
static bool          s_active_low = true;
static led_pattern_t s_pat        = LED_PAT_BOOT_CAL;

static void write_led(bool on) {
    int level = (on ^ s_active_low) ? HIGH : LOW;
    digitalWrite(s_pin, level);
}

void led_init(int pin, bool active_low) {
    s_pin = pin;
    s_active_low = active_low;
    pinMode(s_pin, OUTPUT);
    write_led(false);
}

void led_set_pattern(led_pattern_t pat) {
    s_pat = pat;
}

void led_update(uint32_t now_ms) {
    bool on = false;
    uint32_t phase = now_ms % 1000u;

    switch (s_pat) {
        case LED_PAT_ARMED:
            on = true;
            break;
        case LED_PAT_DISARMED_READY:
            on = (phase < 120u);
            break;
        case LED_PAT_DISARMED_BLOCKED:
            on = (phase < 70u) || (phase >= 160u && phase < 230u);
            break;
        case LED_PAT_BOOT_CAL:
            on = ((now_ms / 80u) % 2u) == 0u;
            break;
        case LED_PAT_LOW_BATT:
            on = (now_ms % 200u) < 100u;
            break;
        case LED_PAT_FAILSAFE:
            on = (now_ms % 100u) < 50u;
            break;
        case LED_PAT_FAULT:
            on = (phase < 80u) || (phase >= 160u && phase < 240u) ||
                 (phase >= 320u && phase < 400u);
            break;
    }
    write_led(on);
}
