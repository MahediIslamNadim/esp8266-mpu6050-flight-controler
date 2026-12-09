// Fixed-slot cooperative microsecond scheduler with zero-drift periodic timing
// (vTaskDelayUntil-equivalent phase lock) and execution/overrun diagnostics.
#pragma once

#include <stdbool.h>
#include <stdint.h>

#define SCHED_MAX_SLOTS 8

typedef void (*sched_fn_t)(float dt_s, uint32_t now_us);
typedef uint32_t (*sched_clock_us_fn_t)(void);

typedef struct {
    const char *name;
    sched_fn_t  fn;
    uint32_t    period_us;
    uint32_t    next_due_us;
    uint32_t    last_actual_us;
    uint32_t    last_exec_us;
    uint32_t    max_exec_us;
    uint32_t    run_count;
    uint32_t    overrun_count;
    bool        enabled;
} sched_slot_t;

typedef struct {
    sched_slot_t        slots[SCHED_MAX_SLOTS];
    uint8_t             count;
    sched_clock_us_fn_t clock_us;
    uint32_t            last_fast_exec_us;
} scheduler_t;

void sched_init(scheduler_t *s, sched_clock_us_fn_t clock_us);
int  sched_add_slot(scheduler_t *s, const char *name, uint32_t rate_hz, sched_fn_t fn);
void sched_run(scheduler_t *s);
void sched_reset_stats(scheduler_t *s);
