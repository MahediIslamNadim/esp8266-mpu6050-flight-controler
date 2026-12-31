#include "scheduler.h"

#include <string.h>

void sched_init(scheduler_t *s, sched_clock_us_fn_t clock_us) {
    if (!s) return;
    memset(s, 0, sizeof(*s));
    s->clock_us = clock_us;
}

int sched_add_slot(scheduler_t *s, const char *name, uint32_t rate_hz, sched_fn_t fn) {
    if (!s || !fn || rate_hz == 0 || rate_hz > 1000000u || s->count >= SCHED_MAX_SLOTS) {
        return -1;
    }
    uint8_t idx = s->count++;
    uint32_t now = s->clock_us ? s->clock_us() : 0;
    sched_slot_t *sl = &s->slots[idx];
    sl->name = name;
    sl->fn = fn;
    sl->period_us = 1000000u / rate_hz;
    sl->last_actual_us = now;
    sl->next_due_us = now + sl->period_us;
    sl->last_exec_us = 0;
    sl->max_exec_us = 0;
    sl->run_count = 0;
    sl->overrun_count = 0;
    sl->enabled = true;
    return (int)idx;
}

void sched_run(scheduler_t *s) {
    if (!s || !s->clock_us) return;

    bool background_ran = false;
    for (uint8_t i = 0; i < s->count; i++) {
        sched_slot_t *sl = &s->slots[i];
        if (!sl->enabled || !sl->fn) continue;

        // Run at most one background task (i >= 2) per scheduler pass so
        // slot 0 (1 kHz gyro+rate) is never starved.
        if (i >= 2 && background_ran) break;

        uint32_t now_us = s->clock_us();
        if ((int32_t)(now_us - sl->next_due_us) < 0) continue;

        uint32_t actual_elapsed = now_us - sl->last_actual_us;
        if (sl->run_count > 0 && actual_elapsed > (sl->period_us * 2u)) {
            sl->overrun_count++;
        }

        // Advance phase without cumulative drift; resync if >2 periods late
        sl->next_due_us += sl->period_us;
        if ((int32_t)(now_us - sl->next_due_us) >= (int32_t)sl->period_us) {
            sl->next_due_us = now_us + sl->period_us;
        }

        // Clamp dt to 4x nominal period so a WiFi stall cannot blow up integrators
        uint32_t clamped_us = actual_elapsed;
        if (clamped_us == 0) clamped_us = sl->period_us;
        if (clamped_us > sl->period_us * 4u) clamped_us = sl->period_us * 4u;
        float dt_s = (float)clamped_us * 1e-6f;

        sl->last_actual_us = now_us;
        sl->fn(dt_s, now_us);

        uint32_t end_us = s->clock_us();
        uint32_t exec_us = end_us - now_us;
        sl->last_exec_us = exec_us;
        if (exec_us > sl->max_exec_us) sl->max_exec_us = exec_us;
        sl->run_count++;

        if (i == 0) s->last_fast_exec_us = exec_us;
        if (i >= 2) background_ran = true;
    }
}

void sched_reset_stats(scheduler_t *s) {
    if (!s) return;
    for (uint8_t i = 0; i < s->count; i++) {
        s->slots[i].max_exec_us = 0;
        s->slots[i].overrun_count = 0;
    }
}
