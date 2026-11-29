#include "app/scheduler.h"

void Scheduler_Init(ScheduledTask_t *t, uint32_t now, uint32_t period_ms) {
    *t = (ScheduledTask_t){.anchor_ms = now, .period_ms = period_ms};
}

bool Scheduler_Due(ScheduledTask_t *t, uint32_t now) {
    if (t->period_ms == 0U) return false;
    const uint32_t elapsed = now - t->anchor_ms;
    if (elapsed < t->period_ms) return false;
    const uint32_t intervals = elapsed/t->period_ms;
    t->anchor_ms += intervals*t->period_ms;
    t->missed += intervals - 1U;
    return true;
}
