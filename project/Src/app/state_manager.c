#include "app/state_manager.h"
#include "app_config.h"
#include "signal-processing/orientation.h"
#include "thresholds.h"
#include <math.h>
#include <stddef.h>

void StateManager_Init(StateManager_t *s) {
    *s = (StateManager_t){0};
    ImuFilter_Init(&s->imu);
    s->imu.mag_bias_uT = (Vec3f_t){APP_MAG_BIAS_X_UT, APP_MAG_BIAS_Y_UT, APP_MAG_BIAS_Z_UT};
    Altitude_Init(&s->altitude, APP_ALTITUDE_WINDOW_MS);
    HeartRate_Init(&s->heart);
    Ema_Init(&s->fall_motion_power, FALL_MOTION_ALPHA);
    ActivityFSM_Init(&s->activity);
    FallFSM_Init(&s->fall);
    s->state.imu_status = s->state.barometer_status = SENSOR_ERR_NOT_READY;
    s->state.ppg_status = s->state.gps_status = SENSOR_ERR_NOT_READY;
}

static void publish_fall(StateManager_t *s) {
    FallFSM_Publish(&s->fall, &s->state.classification);
    s->state.possible_falls = s->fall.possible_count;
    s->state.confirmed_falls = s->fall.confirmed_count;
    s->state.rejected_falls = s->fall.rejected_count;
}

void StateManager_Imu(StateManager_t *s, const IMU_Data_t *imu) {
    ImuFilterOutput_t fast;
    if (!ImuFilter_Update(&s->imu, imu, &fast)) return;
    MotionFeatures_t *m = &s->state.motion;
    s->state.orientation = fast.orientation;
    s->state.accel_g = imu->accel_g;
    s->state.gyro_dps = fast.gyro_dps;
    m->accel_magnitude_g = fast.raw_accel_magnitude_g;
    m->angular_rate_dps = sqrtf(fast.gyro_dps.x*fast.gyro_dps.x + fast.gyro_dps.y*fast.gyro_dps.y +
                                fast.gyro_dps.z*fast.gyro_dps.z);
    m->jerk_g_s = fast.impact_magnitude_rate_g_s;
    m->orientation_valid = fast.orientation.valid;
    Features_Push(&s->window, &fast);
    if (fast.orientation.valid) {
        m->pitch_deg = fast.orientation.pitch_deg;
        m->roll_deg = fast.orientation.roll_deg;
        m->vertical_accel_g = s->window.vertical_g;
        m->dynamic_accel_g = s->window.dynamics_g;
        if (StepDetector_Update(&s->steps, s->window.vertical_g, imu->timestamp_ms))
            Direction_OnStep(&s->direction, s->window.forward_g, imu->timestamp_ms);
    }

    const uint32_t now = imu->timestamp_ms;
    const bool altitude_fresh = m->altitude_valid && now - m->altitude_timestamp_ms <= BARO_STALE_MS;
    const HeartRate_t *pulse = &s->state.heart_rate;
    if (!fast.jerk_valid) {
        Ema_Init(&s->fall_motion_power, FALL_MOTION_ALPHA);
        for (unsigned i = 0U; i < 3U; ++i)
            Ema_Init(&s->fall_accel_baseline[i], FALL_BASELINE_ALPHA);
    }
    const Vec3f_t accel = imu->accel_g;
    const float dx = accel.x - Ema_Update(&s->fall_accel_baseline[0], accel.x);
    const float dy = accel.y - Ema_Update(&s->fall_accel_baseline[1], accel.y);
    const float dz = accel.z - Ema_Update(&s->fall_accel_baseline[2], accel.z);
    const float fast_rms = sqrtf(Ema_Update(&s->fall_motion_power, dx*dx + dy*dy + dz*dz));
    const Vec3f_t gravity = Orientation_Gravity(fast.orientation.attitude);
    const float dot = s->event_gravity.x*gravity.x + s->event_gravity.y*gravity.y + s->event_gravity.z*gravity.z;
    const FallFSM_Input_t evidence = {
        .accel_mag_g = fast.raw_accel_magnitude_g, .accel_valid = true,
        .jerk_g_per_s = fast.impact_magnitude_rate_g_s, .jerk_valid = fast.jerk_valid,
        .gyro_mag_dps = m->angular_rate_dps, .gyro_valid = true,
        .tilt_change_deg = Orientation_TiltChange(dot),
        .tilt_valid = fast.orientation.valid && s->have_event_gravity,
        .motion_rms_g = fast_rms,
        .motion_valid = fast.jerk_valid,
        .altitude_m = m->relative_altitude_m, .altitude_valid = altitude_fresh,
        .pulse_bpm = pulse->bpm, .pulse_valid = pulse->valid && now - pulse->timestamp_ms <= PPG_BEAT_MAX_MS
    };
    FallFSM_Update(&s->fall, &evidence, now);
    if (fast.orientation.valid && s->fall.current_state == FALL_STATE_MONITORING &&
        fabsf(fast.raw_accel_magnitude_g - 1.0f) <= IMU_FUSION_ACCEL_TOL_G &&
        (!s->have_event_gravity || now - s->pose_reference_ms >= FALL_POSE_INTERVAL_MS)) {
        s->pose_reference_ms = now;
        s->event_gravity = gravity;
        s->have_event_gravity = true;
    }
    publish_fall(s);
}

void StateManager_FallIdle(StateManager_t *s, uint32_t now, bool acknowledge) {
    const FallFSM_Input_t idle = {.alert_acknowledged = acknowledge};
    FallFSM_Update(&s->fall, &idle, now);
    publish_fall(s);
}

void StateManager_Barometer(StateManager_t *s, const BMP280_Data_t *bmp) {
    Altitude_Update(&s->altitude, bmp, s->steps.count);
    s->state.motion.altitude_timestamp_ms = s->altitude.timestamp_ms;
    s->state.motion.relative_altitude_m = s->altitude.height_m;
    s->state.motion.altitude_trend_m_s = s->altitude.rate_m_s;
    s->state.motion.altitude_valid = s->altitude.valid;
}

void StateManager_Ppg(StateManager_t *s, const PPG_Data_t *ppg, bool contact) {
    HeartRate_Update(&s->heart, ppg, contact);
    s->state.heart_rate = s->heart.result;
    if (s->heart.result.valid) s->state.last_bpm = s->heart.result.bpm;
}

void StateManager_Features(StateManager_t *s, uint32_t now) {
    MotionFeatures_t *m = &s->state.motion;
    (void)Features_Evaluate(&s->window, now, m);
    m->step_count = s->steps.count;
    m->cadence_spm = StepDetector_Cadence(&s->steps, now);
    m->steps_valid = s->steps.have_sample && now - s->steps.last_sample_ms <= IMU_STALE_MS;
    s->state.motion_overruns = s->window.overruns;
}

void StateManager_Classify(StateManager_t *s, uint32_t now) {
    const SystemState_t snapshot = StateManager_Snapshot(s, now);
    const MotionFeatures_t *m = &snapshot.motion;
    ActivityFeatures_t f = {
        .accel_rms_g = m->accel_rms_g,
        .impact_peak_g = m->impact_peak_g,
        .cadence_spm = m->cadence_spm,
        .altitude_rate_mps = m->altitude_trend_m_s,
        .accel_valid = m->motion_valid, .impact_valid = m->motion_valid,
        .cadence_valid = m->steps_valid, .altitude_valid = m->altitude_valid && s->altitude.trend_valid,
        .stillness_blocked = m->gyro_rms_dps > STILL_GYRO_MAX_DPS ||
                             m->accel_variance_g2 > STILL_VARIANCE_MAX_G2 ||
                             (s->steps.have_step && now - s->steps.last_step_ms <= STEP_MAX_INTERVAL_MS),
        .stair_evidence_failed = s->altitude.step_delta < STAIR_MIN_STEPS ||
                                 fabsf(s->altitude.height_per_step_m) < STAIR_HEIGHT_MIN_M ||
                                 fabsf(s->altitude.height_per_step_m) > STAIR_HEIGHT_MAX_M
    };
    f.direction_valid = Direction_GetScore(&s->direction, now, &f.direction_score);
    ActivityFSM_Update(&s->activity, &f, now);
    ActivityFSM_Publish(&s->activity, &s->state.classification);
    s->state.classification.timestamp_ms = now;
}

SystemState_t StateManager_Snapshot(const StateManager_t *s, uint32_t now) {
    SystemState_t copy = s->state;
    copy.timestamp_ms = now;
    const bool imu_fresh = now - copy.orientation.timestamp_ms <= IMU_STALE_MS;
    copy.orientation.valid &= imu_fresh;
    copy.orientation.quaternion_valid &= imu_fresh;
    copy.orientation.yaw_valid &= imu_fresh;
    copy.motion.orientation_valid &= imu_fresh;
    copy.motion.motion_valid &= now - copy.motion.timestamp_ms <= IMU_STALE_MS + APP_FEATURE_PERIOD_MS && imu_fresh;
    copy.motion.steps_valid &= imu_fresh;
    copy.motion.step_count = s->steps.count;
    copy.motion.cadence_spm = copy.motion.steps_valid ? StepDetector_Cadence(&s->steps, now) : 0.0f;
    copy.motion.altitude_valid &= now - copy.motion.altitude_timestamp_ms <= BARO_STALE_MS;
    copy.heart_rate.valid &= now - copy.heart_rate.timestamp_ms <= PPG_BEAT_MAX_MS;
    copy.gps.fix_valid &= now - copy.gps.timestamp_ms <= GPS_STALE_MS;
    copy.gps.speed_valid &= now - copy.gps.speed_timestamp_ms <= GPS_STALE_MS;
    if (now - copy.gps.satellites_timestamp_ms > GPS_SATELLITES_STALE_MS)
        copy.gps.satellites_in_view = 0U;
    return copy;
}
