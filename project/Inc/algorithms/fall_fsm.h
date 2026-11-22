#ifndef ALGO_FALL_FSM_H
#define ALGO_FALL_FSM_H
#include "app_types.h"
#include "thresholds.h"
typedef struct {
    uint32_t ms;
    float acceleration, pitch, roll;
} FallHistoryPoint;
typedef struct {
    EmergencyState state;
    uint32_t event_ms, suspected, confirmed, rejected;
    uint32_t quiet_since, active_since;
    float pitch_before, roll_before;
    bool impact, posture, quiet, active, acknowledged;
    uint8_t history_head, history_count;
    FallHistoryPoint history[FALL_HISTORY];
} FallFsm;
void fall_update(FallFsm *f, uint32_t now, bool valid, float acceleration, float jerk,
                 float gyro, float pitch, float roll);
void fall_acknowledge(FallFsm *f);
#endif
