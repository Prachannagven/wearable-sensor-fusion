#include "app_types.h"
#include "classification/fall_fsm.h"
#include "classification/activity_fsm.h"

#include <assert.h>
#include <math.h>
#include <stddef.h>

int main(void)
{
    ActivityFSM_t fsm;
    ActivityFSM_Init(&fsm);
    Classification_t snapshot = {.timestamp_ms = 42U, .fall_state = FALL_STATE_ALERT_ACTIVE};
    ActivityFeatures_t gait = {
        .accel_rms_g = 0.2f,
        .cadence_spm = 80.0f,
        .direction_score = 0.8f,
        .accel_valid = true,
        .cadence_valid = true,
        .direction_valid = true
    };

    const uint32_t start = UINT32_MAX - 99U;
    ActivityFSM_Update(&fsm, &gait, start);
    ActivityFSM_Update(&fsm, &gait, start + 999U);
    assert(ActivityFSM_GetOutput(&fsm).state == ACT_UNKNOWN);
    ActivityFSM_Update(&fsm, &gait, start + 1000U);
    ActivityFSM_Update(&fsm, &gait, start + 1500U);
    ActivityFSM_Publish(&fsm, &snapshot);
    assert(snapshot.activity == ACT_WALKING && snapshot.direction == DIR_FORWARD);
    assert(snapshot.confidence_pct == 53U);
    assert(snapshot.timestamp_ms == 42U && snapshot.fall_state == FALL_STATE_ALERT_ACTIVE);

    gait.altitude_valid = true;
    gait.altitude_rate_mps = 0.2f;
    ActivityFSM_Update(&fsm, &gait, start + 1600U);
    ActivityFSM_Update(&fsm, &gait, start + 2600U);
    ActivityFSM_Publish(&fsm, &snapshot);
    assert(snapshot.activity == ACT_WALKING_UPSTAIRS && snapshot.direction == DIR_UNKNOWN);

    gait.cadence_spm = 130.0f;
    gait.impact_peak_g = 0.5f;
    gait.impact_valid = true;
    ActivityFSM_Update(&fsm, &gait, start + 2700U);
    ActivityFSM_Update(&fsm, &gait, start + 3700U);
    ActivityFSM_Publish(&fsm, &snapshot);
    assert(snapshot.activity == ACT_RUNNING && snapshot.confidence_pct == 100U);

    gait.accel_rms_g = NAN;
    ActivityFSM_Update(&fsm, &gait, start + 3800U);
    ActivityFSM_Publish(&fsm, &snapshot);
    assert(snapshot.activity == ACT_RUNNING && snapshot.confidence_pct == 0U);
    ActivityFSM_Update(&fsm, NULL, start + 4800U);
    ActivityFSM_Publish(&fsm, &snapshot);
    assert(snapshot.activity == ACT_UNKNOWN && snapshot.direction == DIR_UNKNOWN);
    return 0;
}
