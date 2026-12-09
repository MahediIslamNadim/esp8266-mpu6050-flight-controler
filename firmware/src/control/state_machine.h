// Arming / failsafe state machine (plan §1.5 failsafe ladder, M3 arming checks).
#pragma once
#include <stdint.h>
#include <stdbool.h>

typedef enum {
    ST_DISARMED = 0,
    ST_ARMED    = 1,
    ST_FAILSAFE = 2
} fc_state_t;

typedef struct {
    fc_state_t state;
    uint32_t last_link_ms;
    uint32_t failsafe_enter_ms;
} fc_sm_t;

#define FS_HOLD_MS      200    // link loss -> hold hover
#define FS_LEVEL_MS     500    // then auto-level descent ramp
#define FS_DISARM_MS    1500   // then motors off

void sm_init(fc_sm_t *s);
void sm_on_link_packet(fc_sm_t *s, uint32_t now_ms);
// Returns the (possibly overridden) state; disarm logic lives here.
fc_state_t sm_update(fc_sm_t *s, uint32_t now_ms, bool link_ok);
bool sm_arm_checks_ok(bool link_ok, bool gyro_calm, bool level, bool batt_ok);
