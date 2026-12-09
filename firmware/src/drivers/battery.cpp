#include "battery.h"

#include <Arduino.h>

#define BATT_SAMPLE_INTERVAL_MS 50u
#define BATT_HYSTERESIS_MV      60u

static uint16_t     s_adc_scale_mv = 4200u;
static uint16_t     s_warn_mv      = 3400u;
static uint16_t     s_crit_mv      = 3200u;
static float        s_filt_mv      = 3800.0f;
static uint32_t     s_last_read_ms = 0;
static batt_state_t s_state        = BATT_STATE_OK;

static uint16_t read_raw_mv(void) {
    int raw = analogRead(A0);
    if (raw < 0) raw = 0;
    if (raw > 1024) raw = 1024;
    return (uint16_t)(((uint32_t)raw * (uint32_t)s_adc_scale_mv) / 1024u);
}

void battery_configure(uint16_t adc_scale_mv, uint16_t warn_mv, uint16_t crit_mv) {
    s_adc_scale_mv = (adc_scale_mv >= 2500u) ? adc_scale_mv : 4200u;
    s_warn_mv      = warn_mv;
    s_crit_mv      = (crit_mv < warn_mv) ? crit_mv : (uint16_t)(warn_mv - 150u);
}

bool battery_init(uint16_t adc_scale_mv, uint16_t warn_mv, uint16_t crit_mv) {
    battery_configure(adc_scale_mv, warn_mv, crit_mv);
    uint32_t sum = 0;
    for (int i = 0; i < 4; i++) {
        sum += read_raw_mv();
        delay(2);
    }
    s_filt_mv = (float)(sum / 4u);
    // If A0 is left unconnected on bench (<500 mV), default to nominal 3.85V
    // only if bench-testing without divider? Keep real reading unless 0 noise,
    // wait: real safety requires reporting true mV so low-batt check catches open wire!
    s_last_read_ms = millis();
    s_state = BATT_STATE_OK;
    battery_update(s_last_read_ms + BATT_SAMPLE_INTERVAL_MS);
    return true;
}

void battery_update(uint32_t now_ms) {
    if ((uint32_t)(now_ms - s_last_read_ms) < BATT_SAMPLE_INTERVAL_MS) {
        return;
    }
    s_last_read_ms = now_ms;

    float sample_mv = (float)read_raw_mv();
    // Exponential moving average (alpha = 0.15 -> ~300 ms time constant @ 20 Hz)
    s_filt_mv += 0.15f * (sample_mv - s_filt_mv);
    uint16_t mv = (uint16_t)(s_filt_mv + 0.5f);

    switch (s_state) {
        case BATT_STATE_OK:
            if (mv <= s_crit_mv) s_state = BATT_STATE_CRIT;
            else if (mv <= s_warn_mv) s_state = BATT_STATE_WARN;
            break;
        case BATT_STATE_WARN:
            if (mv <= s_crit_mv) s_state = BATT_STATE_CRIT;
            else if (mv >= (uint16_t)(s_warn_mv + BATT_HYSTERESIS_MV)) s_state = BATT_STATE_OK;
            break;
        case BATT_STATE_CRIT:
            if (mv >= (uint16_t)(s_crit_mv + BATT_HYSTERESIS_MV)) s_state = BATT_STATE_WARN;
            break;
    }
}

uint16_t battery_get_mv(void) {
    return (uint16_t)(s_filt_mv + 0.5f);
}

batt_state_t battery_get_state(void) {
    return s_state;
}

bool is_low_battery(uint16_t batt_mv) {
    return batt_mv <= s_warn_mv;
}

float battery_throttle_scale(void) {
    uint16_t mv = battery_get_mv();
    if (mv >= s_warn_mv) return 1.0f;
    if (mv <= s_crit_mv) return 0.65f;
    float span = (float)(s_warn_mv - s_crit_mv);
    if (span < 1.0f) return 0.65f;
    float frac = (float)(mv - s_crit_mv) / span;
    return 0.65f + 0.35f * frac;
}
