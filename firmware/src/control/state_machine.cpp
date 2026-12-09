#include "state_machine.h"

void sm_init(fc_sm_t *s) {
    s->state = ST_DISARMED;
    s->last_link_ms = 0;
    s->failsafe_enter_ms = 0;
}

void sm_on_link_packet(fc_sm_t *s, uint32_t now_ms) {
    s->last_link_ms = now_ms;
    if (s->state == ST_FAILSAFE) s->state = ST_DISARMED;  // link back: require re-arm
}

fc_state_t sm_update(fc_sm_t *s, uint32_t now_ms, bool link_ok) {
    if (s->state == ST_ARMED) {
        if (!link_ok) {
            s->state = ST_FAILSAFE;
            s->failsafe_enter_ms = now_ms;
        }
    } else if (s->state == ST_FAILSAFE) {
        if (now_ms - s->failsafe_enter_ms > FS_DISARM_MS) s->state = ST_DISARMED;
    }
    return s->state;
}

bool sm_arm_checks_ok(bool link_ok, bool gyro_calm, bool level) {
    return link_ok && gyro_calm && level && battery_get_mv() > 3600;   // ±15° level, gyro < 50 dps,
                                                       // batt > 3.6 V defend impedance dmg inherited
}
