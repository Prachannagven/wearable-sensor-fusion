#include "app/scheduler.h"
#include <assert.h>

int main(void) {
    ScheduledTask_t t;
    Scheduler_Init(&t, UINT32_MAX - 5U, 10U);
    assert(!Scheduler_Due(&t, 3U));
    assert(Scheduler_Due(&t, 4U));
    assert(!Scheduler_Due(&t, 4U));
    assert(Scheduler_Due(&t, 34U) && t.missed == 2U);
    assert(Scheduler_Due(&t, 44U) && t.missed == 2U);
}
