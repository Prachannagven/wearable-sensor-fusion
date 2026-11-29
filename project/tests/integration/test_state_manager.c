#include "app/state_manager.h"
#include <assert.h>
#include <math.h>

static void test_last_bpm(void) {
    StateManager_t s;
    StateManager_Init(&s);
    assert(StateManager_Snapshot(&s, 0U).last_bpm == 0U);

    PPG_Data_t p = {.valid = true};
    for (unsigned i = 0; i < 1800U; ++i) {
        p.ir = (uint32_t)(40000.0f + 500.0f * sinf(6.2831853f * 1.2f * i / 100.0f));
        p.timestamp_ms = 10U * i;
        StateManager_Ppg(&s, &p, true);
    }
    const SystemState_t live = StateManager_Snapshot(&s, p.timestamp_ms);
    assert(live.heart_rate.valid && live.last_bpm == live.heart_rate.bpm);
    assert(live.last_bpm >= 71U && live.last_bpm <= 73U);

    const SystemState_t stale = StateManager_Snapshot(&s, p.timestamp_ms + 2000U);
    assert(!stale.heart_rate.valid && stale.last_bpm == live.last_bpm);
    StateManager_Ppg(&s, &p, false);
    const SystemState_t disconnected = StateManager_Snapshot(&s, p.timestamp_ms);
    assert(!disconnected.heart_rate.valid && disconnected.last_bpm == live.last_bpm);
}

static void test_still_with_resting_offset(void) {
    StateManager_t s;
    StateManager_Init(&s);
    IMU_Data_t imu = {.valid = true, .accel_g = {0, 0, 1.106f}};
    for (unsigned i = 1U; i <= IMU_CAL_SAMPLES + 400U; ++i) {
        imu.timestamp_ms = 10U * i;
        imu.accel_g.z = i % 2U ? 1.103f : 1.109f;
        StateManager_Imu(&s, &imu);
        if (i % 10U == 0U) StateManager_Features(&s, imu.timestamp_ms);
        if (i % 20U == 0U) StateManager_Classify(&s, imu.timestamp_ms);
    }
    assert(s.state.motion.motion_valid && s.state.motion.step_count == 0U);
    assert(s.state.classification.activity == ACT_STANDING_STILL);
}

static void test_fast_fall(void) {
    StateManager_t s;
    StateManager_Init(&s);
    IMU_Data_t imu = {.valid = true, .accel_g = {0, 0, 1.106f}};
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
    imu.accel_g.z = 1.106f;
    for (unsigned i = 0U; i < 550U; ++i) {
        imu.timestamp_ms += 10U;
        StateManager_Imu(&s, &imu);
    }
    assert(s.state.confirmed_falls == 0U);
    for (unsigned i = 0U; i < 150U; ++i) {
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
    test_last_bpm();
    test_still_with_resting_offset();
    StateManager_t s;
    StateManager_Init(&s);
    const uint32_t stamp = UINT32_MAX - 2U;
    s.state.orientation = (Orientation_t){.timestamp_ms = stamp, .valid = true,
                                          .quaternion_valid = true, .yaw_valid = true};
    s.state.motion.orientation_valid = true;
    s.state.motion.motion_valid = true;
    s.state.motion.timestamp_ms = stamp;
    s.state.heart_rate = (HeartRate_t){.timestamp_ms = stamp, .valid = true, .bpm = 74U};
    s.state.gps = (GPS_Data_t){.timestamp_ms = stamp, .fix_valid = true,
                              .satellites_in_view = 2U, .satellites_timestamp_ms = stamp};
    s.state.classification.fall_state = FALL_STATE_ALERT_ACTIVE;
    const SystemState_t fresh = StateManager_Snapshot(&s, 10U);
    assert(fresh.timestamp_ms == 10U && fresh.orientation.yaw_valid && fresh.gps.fix_valid);
    s.state.heart_rate.bpm = 81U;
    assert(fresh.heart_rate.bpm == 74U);
    const SystemState_t stale = StateManager_Snapshot(&s, 3500U);
    assert(!stale.orientation.valid && !stale.orientation.yaw_valid && !stale.motion.motion_valid);
    assert(!stale.heart_rate.valid && !stale.gps.fix_valid);
    assert(stale.gps.satellites_in_view == 2U);
    assert(StateManager_Snapshot(&s, 11000U).gps.satellites_in_view == 0U);
    assert(stale.classification.fall_state == FALL_STATE_ALERT_ACTIVE);
    assert(s.state.orientation.yaw_valid && s.state.gps.fix_valid);
}
