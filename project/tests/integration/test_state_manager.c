#include "app/state_manager.h"
#include <assert.h>

static void test_fast_fall(void) {
    StateManager_t s;
    StateManager_Init(&s);
    IMU_Data_t imu = {.valid = true, .accel_g = {0, 0, 1}};
    for (unsigned i = 0U; i < IMU_CAL_SAMPLES + 100U; ++i) {
        imu.timestamp_ms += 10U;
        StateManager_Imu(&s, &imu);
    }
    assert(s.imu.calibrated);
    imu.accel_g.z = 3.5f;
    for (unsigned i = 0U; i < 4U; ++i) {
        imu.timestamp_ms += 10U;
        StateManager_Imu(&s, &imu);
    }
    assert(s.state.possible_falls == 1U);
    imu.accel_g.z = 1.0f;
    for (unsigned i = 0U; i < 400U; ++i) {
        imu.timestamp_ms += 10U;
        StateManager_Imu(&s, &imu);
    }
    assert(s.state.confirmed_falls == 1U && s.state.rejected_falls == 0U);
    const SystemState_t alert = StateManager_Snapshot(&s, imu.timestamp_ms);
    assert(alert.classification.fall_state == FALL_STATE_ALERT_ACTIVE);
    assert(alert.classification.fall_event_valid);
    StateManager_FallIdle(&s, imu.timestamp_ms + 10U, true);
    assert(s.state.classification.fall_state == FALL_STATE_MONITORING);
    assert(s.state.classification.fall_event_ms == alert.classification.fall_event_ms);
}

int main(void) {
    test_fast_fall();
    StateManager_t s;
    StateManager_Init(&s);
    const uint32_t stamp = UINT32_MAX - 2U;
    s.state.orientation = (Orientation_t){.timestamp_ms = stamp, .valid = true,
                                          .quaternion_valid = true, .yaw_valid = true};
    s.state.motion.orientation_valid = true;
    s.state.motion.motion_valid = true;
    s.state.motion.timestamp_ms = stamp;
    s.state.heart_rate = (HeartRate_t){.timestamp_ms = stamp, .valid = true, .bpm = 74U};
    s.state.gps = (GPS_Data_t){.timestamp_ms = stamp, .fix_valid = true};
    s.state.classification.fall_state = FALL_STATE_ALERT_ACTIVE;
    const SystemState_t fresh = StateManager_Snapshot(&s, 10U);
    assert(fresh.timestamp_ms == 10U && fresh.orientation.yaw_valid && fresh.gps.fix_valid);
    s.state.heart_rate.bpm = 81U;
    assert(fresh.heart_rate.bpm == 74U);
    const SystemState_t stale = StateManager_Snapshot(&s, 3500U);
    assert(!stale.orientation.valid && !stale.orientation.yaw_valid && !stale.motion.motion_valid);
    assert(!stale.heart_rate.valid && !stale.gps.fix_valid);
    assert(stale.classification.fall_state == FALL_STATE_ALERT_ACTIVE);
    assert(s.state.orientation.yaw_valid && s.state.gps.fix_valid);
}
