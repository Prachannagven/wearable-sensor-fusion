#include "algorithms/activity_fsm.h"
#include "thresholds.h"
#include <assert.h>

static void check(ActivityFsm *f, ActivityEvidence *e, uint32_t now, MovementState expected)
{
    activity_update(f, e, now);
    assert(f->state == expected);
}

int main(void)
{
    ActivityFsm f = {0};
    ActivityEvidence e = {.motion_valid = true};
    check(&f, &e, 0u, MOVEMENT_UNKNOWN);
    check(&f, &e, STATIONARY_CONFIRM_MS, NO_MOVEMENT);
    e.cadence = 104.0f;
    e.trend_valid = true;
    e.steps = 6u;
    e.pitch_range = 10.0f;
    e.height_change = 1.2f;
    e.height_per_step = 0.2f;
    check(&f, &e, 2000u, NO_MOVEMENT);
    check(&f, &e, 2000u + MOTION_CONFIRM_MS, STAIRS_UP);
    e.height_change = 0.4f;
    check(&f, &e, 3000u, STAIRS_UP);
    e.height_change = 0.0f;
    check(&f, &e, 4000u, STAIRS_UP);
    check(&f, &e, 4000u + MOTION_CONFIRM_MS, WALKING);
    e.cadence = 160.0f;
    e.rms = 0.3f;
    check(&f, &e, 5000u, WALKING);
    check(&f, &e, 5000u + MOTION_CONFIRM_MS, RUNNING);
    e.cadence = 140.0f;
    e.rms = 0.2f;
    check(&f, &e, 6000u, RUNNING);
    e.motion_valid = false;
    check(&f, &e, 6200u, MOVEMENT_UNKNOWN);
    assert(activity_direction(WALKING, &e, false, 1.0f) == DIRECTION_UNKNOWN);
    return 0;
}
