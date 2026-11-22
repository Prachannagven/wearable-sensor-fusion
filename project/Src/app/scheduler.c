#include "app/scheduler.h"
#include "periph-drivers/timer.h"

void scheduler_start(PeriodicTask *task, uint32_t first_ms, uint32_t period_ms)
{
    *task = (PeriodicTask){first_ms, period_ms, 0u};
}

bool scheduler_due(PeriodicTask *task, uint32_t now_ms)
{
    if (task->period_ms == 0u || !time_due(now_ms, task->next_ms)) return false;
    uint32_t missed = (now_ms - task->next_ms) / task->period_ms;
    task->missed += missed;
    task->next_ms += (missed + 1u) * task->period_ms;
    return true;
}
