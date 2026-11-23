#include "app_types.h"
#include "signal-processing/calibration.h"
#include "signal-processing/feature_extraction.h"
#include "classification/activity_fsm.h"
#include "classification/direction_estimation.h"
#include "classification/fall_fsm.h"

#include <assert.h>

int main(void) {
    assert(SENSOR_OK == 0 && SENSOR_ERR_BUS == -1 && SENSOR_ERR_TIMEOUT == -2);
    assert(SENSOR_ERR_ID == -3 && SENSOR_ERR_PARAM == -4);
    assert(SENSOR_ERR_NOT_READY == -5 && SENSOR_BUSY == -6);
    assert(ACT_UNKNOWN == 0 && ACT_STANDING_STILL == 1 && ACT_WALKING == 2);
    assert(ACT_RUNNING == 3 && ACT_WALKING_UPSTAIRS == 4 && ACT_WALKING_DOWNSTAIRS == 5);
    assert(DIR_UNKNOWN == 0 && DIR_FORWARD == 1 && DIR_BACKWARD == 2);
    assert(FALL_STATE_MONITORING == 0 && FALL_STATE_IMPACT_VERIFY == 1);
    assert(FALL_STATE_INACTIVITY_CHECK == 2 && FALL_STATE_ALERT_ACTIVE == 3);

    SystemState_t state = {0};
    assert(state.classification.activity == ACT_UNKNOWN);
    assert(state.classification.direction == DIR_UNKNOWN);
    assert(!state.classification.fall_event_valid && !state.gps.fix_valid);

    state.classification.activity = ACT_RUNNING;
    state.classification.direction = DIR_BACKWARD;
    state.classification.fall_state = FALL_STATE_ALERT_ACTIVE;
    state.classification.fall_event_valid = true;
    state.classification.fall_event_ms = 100U;

    state.classification.activity = ACT_STANDING_STILL;
    state.classification.direction = DIR_UNKNOWN;
    assert(state.classification.fall_state == FALL_STATE_ALERT_ACTIVE);
    assert(state.classification.fall_event_valid && state.classification.fall_event_ms == 100U);
    return 0;
}
