#ifndef SCHEDULER_H
#define SCHEDULER_H
#include <stdbool.h>
#include <stdint.h>

typedef struct {
    uint32_t anchor_ms, period_ms, missed;
} ScheduledTask_t;

/* Schedule from a common boot timestamp. Caller supplies a positive period. */
void Scheduler_Init(ScheduledTask_t *task, uint32_t now, uint32_t period_ms);
/* Skip missed releases, keeping phase. Each call releases at most one job. */
bool Scheduler_Due(ScheduledTask_t *task, uint32_t now);
#endif
