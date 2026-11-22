#ifndef THRESHOLDS_H
#define THRESHOLDS_H
/* Provisional prototype thresholds. Validate against the mounting and labeled data. */
#define IMU_STALE_MS 100u
#define BARO_STALE_MS 500u
#define GPS_STALE_MS 3000u
#define PPG_STALE_MS 150u
#define CALIBRATION_MS 5000u
#define CALIBRATION_MIN_SAMPLES 300u
#define CALIBRATION_GYRO_DPS 8.0f
#define CALIBRATION_GRAVITY_ERROR_G 0.12f
#define ORIENTATION_TAU_S 0.5f
#define ORIENTATION_GRAVITY_ERROR_G 0.20f
#define STEP_ALPHA 0.25f
#define STEP_PROMINENCE_G 0.10f
#define STEP_MIN_MS 240u
#define STEP_MAX_MS 1500u
#define STEP_CADENCE_ALPHA 0.3f
#define MOTION_WINDOW 100u /* 100 bins at 20 ms each. */
#define MOTION_BIN_MS 20u
#define STATIONARY_VAR_G2 0.003f
#define STATIONARY_GYRO_DPS 12.0f
#define WALK_MIN_SPM 40.0f
#define RUN_ENTER_SPM 145.0f
#define RUN_EXIT_SPM 130.0f
#define RUN_ENTER_RMS_G 0.24f
#define RUN_EXIT_RMS_G 0.19f
#define MOTION_CONFIRM_MS 600u
#define STATIONARY_CONFIRM_MS 1000u
#define MOTION_DWELL_MS 600u
#define ALT_FILTER_ALPHA 0.20f
#define ALT_WINDOW 6u /* One sample every 500 ms gives a 3-second baseline. */
#define ALT_BIN_MS 500u
#define STAIR_DELTA_M 0.65f
#define STAIR_EXIT_DELTA_M 0.35f
#define STAIR_STEP_M 0.10f
#define STAIR_STEPS 3u
#define STAIR_PITCH_RANGE_DEG 5.0f
#define DIRECTION_MOUNT_SIGN 1.0f
/* Enable only after calibrating direction on the intended mounting position. */
#define DIRECTION_CALIBRATED 0
#define DIRECTION_ACCEL_G 0.08f
#define DIRECTION_PITCH_DEG 5.0f
#define FALL_IMPACT_G 2.6f
#define FALL_JERK_GPS 35.0f
#define FALL_ROTATION_DPS 160.0f
#define FALL_POSTURE_DEG 35.0f
#define FALL_QUIET_G 0.12f
#define FALL_QUIET_DPS 12.0f
#define FALL_QUIET_MS 1200u
#define FALL_TIMEOUT_MS 3500u
#define FALL_RECOVERY_MS 500u
#define FALL_HISTORY 24u
#define PPG_DC_ALPHA 0.025f
#define PPG_AC_ALPHA 0.30f
#define PPG_MIN_DC 4000.0f
#define PPG_MAX_DC 64000.0f
#define PPG_MIN_AC 30.0f
#define PPG_MIN_BEAT_MS 300u
#define PPG_MAX_BEAT_MS 1500u
#define PPG_MAX_INTERVAL_ERROR 0.30f
#define PPG_MIN_GOOD_INTERVALS 3u
#endif
