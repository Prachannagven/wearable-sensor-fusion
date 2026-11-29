#include "classification/fall_fsm.h"
#include "classification/activity_fsm.h"
#include "app_types.h"
#include "thresholds.h"

#include <assert.h>
#include <math.h>
#include <stddef.h>

static const FallFSM_Input_t impact = {.accel_mag_g = 3.0f, .accel_valid = true};
static const FallFSM_Input_t rotation = {.gyro_mag_dps = 200.0f, .gyro_valid = true};
static const FallFSM_Input_t still = {
    .motion_rms_g = 0.01f, .motion_valid = true, .accel_mag_g = 1.1f, .accel_valid = true
};
static const FallFSM_Input_t weak_jolt = {.jerk_g_per_s = -JERK_CANDIDATE_G_PER_S, .jerk_valid = true};

static void test_verification_deadline(void)
{
    FallFSM_t fsm;
    const uint32_t start = UINT32_MAX - 499U;
    FallFSM_Init(&fsm);
    FallFSM_Update(&fsm, &weak_jolt, start);
    FallFSM_Update(&fsm, &rotation, start + 1199U);
    assert(FallFSM_GetOutput(&fsm).state == FALL_STATE_INACTIVITY_CHECK);
    FallFSM_Init(&fsm);
    FallFSM_Update(&fsm, &weak_jolt, start);
    FallFSM_Update(&fsm, &rotation, start + 1200U);
    assert(FallFSM_GetOutput(&fsm).state == FALL_STATE_MONITORING);
}

static void test_stillness_and_publication(void)
{
    FallFSM_t fsm;
    Classification_t snapshot = {.timestamp_ms = 42U, .activity = ACT_RUNNING};
    FallFSM_Init(&fsm);
    FallFSM_Update(&fsm, &impact, 0U);
    FallFSM_Publish(&fsm, &snapshot);
    assert(snapshot.fall_state == FALL_STATE_IMPACT_VERIFY && !snapshot.fall_event_valid);
    FallFSM_Update(&fsm, &still, 10U);
    FallFSM_Update(&fsm, &still, 20U);

    FallFSM_Input_t invalid_rms = {.motion_rms_g = NAN, .motion_valid = true};
    FallFSM_Update(&fsm, &invalid_rms, 1020U);
    assert(FallFSM_GetOutput(&fsm).state == FALL_STATE_INACTIVITY_CHECK);

    const uint32_t confirmed_at = 1030U + POST_IMPACT_STILLNESS_MS;
    for (uint32_t now = 1030U; now < confirmed_at; now += 10U)
        FallFSM_Update(&fsm, &still, now);
    assert(!FallFSM_GetOutput(&fsm).alert_active);
    FallFSM_Update(&fsm, &still, confirmed_at);
    FallFSM_Publish(&fsm, &snapshot);
    assert(snapshot.fall_state == FALL_STATE_ALERT_ACTIVE);
    assert(snapshot.fall_event_valid && snapshot.fall_event_ms == 0U);
    assert(snapshot.timestamp_ms == 42U && snapshot.activity == ACT_RUNNING);
    assert(FallFSM_GetOutput(&fsm).confirmation_timestamp_ms == confirmed_at);

    FallFSM_Update(&fsm, NULL, confirmed_at + 10U);
    assert(FallFSM_GetOutput(&fsm).alert_active);
    FallFSM_Input_t acknowledgment = {.alert_acknowledged = true};
    FallFSM_Update(&fsm, &acknowledgment, confirmed_at + 20U);
    FallFSM_Publish(&fsm, &snapshot);
    assert(snapshot.fall_state == FALL_STATE_MONITORING);
    assert(snapshot.fall_event_valid && snapshot.fall_event_ms == 0U);

    FallFSM_Update(&fsm, &weak_jolt, confirmed_at + 30U);
    FallFSM_Update(&fsm, NULL, confirmed_at + 30U + IMPACT_VERIFY_WINDOW_MS);
    FallFSM_Publish(&fsm, &snapshot);
    assert(snapshot.fall_state == FALL_STATE_MONITORING);
    assert(snapshot.fall_event_valid && snapshot.fall_event_ms == 0U);
}

static void test_hard_jerk_and_implausible_rest(void)
{
    FallFSM_t fsm;
    FallFSM_Init(&fsm);
    const FallFSM_Input_t jolt = {
        .accel_mag_g = 1.31f, .accel_valid = true, .jerk_g_per_s = 31.14f, .jerk_valid = true
    };
    FallFSM_Update(&fsm, &weak_jolt, 0U);
    FallFSM_Update(&fsm, &jolt, 200U);
    assert(FallFSM_GetOutput(&fsm).state == FALL_STATE_INACTIVITY_CHECK);

    FallFSM_Input_t abnormal = still;
    abnormal.accel_mag_g = 4.4f;
    FallFSM_Update(&fsm, &abnormal, 210U);
    FallFSM_Update(&fsm, &abnormal, 210U + MOTION_RESUME_DWELL_MS);
    assert(FallFSM_GetOutput(&fsm).state == FALL_STATE_MONITORING);
    assert(fsm.confirmed_count == 0U && fsm.rejected_count == 1U);
}

static void test_missing_freefall_sample(void)
{
    FallFSM_t fsm;
    FallFSM_Init(&fsm);
    FallFSM_Input_t low_acceleration = {.accel_mag_g = 0.1f, .accel_valid = true};
    FallFSM_Update(&fsm, &low_acceleration, 0U);
    FallFSM_Update(&fsm, NULL, 40U);
    FallFSM_Update(&fsm, &low_acceleration, 80U);
    assert(FallFSM_GetOutput(&fsm).state == FALL_STATE_MONITORING);
    FallFSM_Update(&fsm, &low_acceleration, 160U);
    assert(FallFSM_GetOutput(&fsm).state == FALL_STATE_IMPACT_VERIFY);
}

int main(void)
{
    test_verification_deadline();
    test_stillness_and_publication();
    test_hard_jerk_and_implausible_rest();
    test_missing_freefall_sample();
    return 0;
}
