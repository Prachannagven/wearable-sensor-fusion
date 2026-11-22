#ifndef APP_SCHEDULER_H
#define APP_SCHEDULER_H
#include <stdbool.h>
#include <stdint.h>
typedef struct {
    uint32_t next_ms, period_ms, missed;
} PeriodicTask;
void scheduler_start(PeriodicTask *task, uint32_t first_ms, uint32_t period_ms);
bool scheduler_due(PeriodicTask *task, uint32_t now_ms);
#endif
