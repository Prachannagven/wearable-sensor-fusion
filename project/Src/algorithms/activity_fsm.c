#include "algorithms/activity_fsm.h"
#include "thresholds.h"
#include <math.h>

static MovementState classify(MovementState current, const ActivityEvidence *e)
{
    if (!e->motion_valid) return MOVEMENT_UNKNOWN;
    if (e->cadence < WALK_MIN_SPM) {
        return e->variance < STATIONARY_VAR_G2 && e->gyro < STATIONARY_GYRO_DPS ?
            NO_MOVEMENT : MOVEMENT_UNKNOWN;
    }
    bool running = current == RUNNING;
    if (e->cadence >= (running ? RUN_EXIT_SPM : RUN_ENTER_SPM) &&
        e->rms >= (running ? RUN_EXIT_RMS_G : RUN_ENTER_RMS_G)) return RUNNING;
    if (e->trend_valid && e->steps >= STAIR_STEPS && e->pitch_range >= STAIR_PITCH_RANGE_DEG) {
        float up = current == STAIRS_UP ? STAIR_EXIT_DELTA_M : STAIR_DELTA_M;
        float down = current == STAIRS_DOWN ? STAIR_EXIT_DELTA_M : STAIR_DELTA_M;
        if (e->height_change >= up && e->height_per_step >= STAIR_STEP_M) return STAIRS_UP;
        if (e->height_change <= -down && e->height_per_step <= -STAIR_STEP_M) return STAIRS_DOWN;
    }
    return WALKING;
}

void activity_update(ActivityFsm *fsm, const ActivityEvidence *e, uint32_t now)
{
    MovementState candidate = classify(fsm->state, e);
    if (candidate != fsm->candidate) {
        fsm->candidate = candidate;
        fsm->candidate_ms = now;
    }
    if (candidate == fsm->state) return;
    uint32_t confirm = candidate == NO_MOVEMENT ? STATIONARY_CONFIRM_MS : MOTION_CONFIRM_MS;
    if (!e->motion_valid ||
        (now - fsm->candidate_ms >= confirm && now - fsm->entered_ms >= MOTION_DWELL_MS)) {
        fsm->state = candidate;
        fsm->entered_ms = now;
    }
}

Direction activity_direction(MovementState state, const ActivityEvidence *e, bool calibrated,
                             float forward_axis_sign)
{
    if (!calibrated || !e->motion_valid || (state != WALKING && state != RUNNING)) {
        return DIRECTION_UNKNOWN;
    }
    float acceleration = e->forward_g * forward_axis_sign;
    float lean = -e->pitch * forward_axis_sign;
    if (fabsf(acceleration) < DIRECTION_ACCEL_G || fabsf(lean) < DIRECTION_PITCH_DEG ||
        acceleration * lean <= 0.0f) return DIRECTION_UNKNOWN;
    return acceleration > 0.0f ? DIRECTION_FORWARD : DIRECTION_BACKWARD;
}
