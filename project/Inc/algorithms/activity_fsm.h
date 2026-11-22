#ifndef ALGO_ACTIVITY_FSM_H
#define ALGO_ACTIVITY_FSM_H
#include "app_types.h"
typedef struct {
    float cadence, variance, rms, gyro, pitch_range, pitch, forward_g;
    float height_change, height_per_step;
    uint32_t steps;
    bool motion_valid, trend_valid;
} ActivityEvidence;
typedef struct {
    MovementState state, candidate;
    uint32_t entered_ms, candidate_ms;
} ActivityFsm;
void activity_update(ActivityFsm *fsm, const ActivityEvidence *e, uint32_t now);
Direction activity_direction(MovementState state, const ActivityEvidence *e, bool calibrated,
                             float forward_axis_sign);
#endif
