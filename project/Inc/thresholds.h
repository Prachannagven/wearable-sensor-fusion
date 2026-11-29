#ifndef THRESHOLDS_H
#define THRESHOLDS_H

/* Initial engineering values. Validate on the actual mounting and sensor units. */
#define IMU_CAL_ACCEL_TOL_G     0.15f /* Maximum stationary deviation from 1 g. */
#define IMU_CAL_GYRO_MAX_DPS    8.0f  /* Reject rotation during bias estimation. */
#define IMU_CAL_DELTA_G         0.04f /* Maximum change from the initial stationary vector. */
#define IMU_MAX_GAP_MS          50U  /* Reset orientation and derivative history after a gap. */
#define IMU_MADGWICK_BETA       0.08f /* Gradient correction rate in 1/s. */
#define MAG_MIN_UT              20.0f /* Lower plausible ambient field, in microtesla. */
#define MAG_MAX_UT              70.0f /* Upper plausible ambient field, in microtesla. */
#define MAG_HORIZONTAL_MIN      0.15f /* Minimum horizontal fraction for usable heading. */
#define STEP_PROMINENCE_G       0.12f /* Peak height above the preceding trough. */
#define STEP_MIN_PEAK_G         0.04f /* Minimum positive gravity-removed vertical peak. */
#define STEP_MIN_INTERVAL_MS    250U /* Refractory interval. */
#define STEP_MAX_INTERVAL_MS   1700U /* Cadence expiry and maximum valid step interval. */
#define STILL_GYRO_MAX_DPS       8.0f /* Maximum window RMS for stillness. */
#define STILL_VARIANCE_MAX_G2    0.007f /* Maximum window variance for stillness. */
#define STAIR_HEIGHT_MIN_M       0.035f /* Minimum height change per detected step. */
#define STAIR_HEIGHT_MAX_M       0.32f /* Maximum height change per step. */
#define STAIR_MIN_STEPS          2U   /* Minimum steps in the altitude window. */
#define PPG_AC_MIN_COUNTS       30.0f /* Minimum mean absolute AC. */
#define PPG_AC_MAX_FRACTION     0.10f /* Maximum AC relative to DC. */
#define PPG_BEAT_MIN_MS         300U  /* 200 bpm upper bound. */
#define PPG_BEAT_MAX_MS        1500U  /* 40 bpm lower bound. */
#define PPG_BPM_JUMP            25.0f /* Reject isolated jumps in bpm. */
#define PPG_MIN_BPM             40.0f
#define PPG_MAX_BPM            200.0f
#define FALL_POSE_INTERVAL_MS 250U /* Minimum interval between monitoring pose references. */
#define IMU_FUSION_ACCEL_TOL_G 0.30f /* Maximum allowed deviation from 1 g for gravity correction. */
#define FALL_MOTION_ALPHA 0.12f /* Fast mean-square smoothing, about 80 ms at 100 Hz. */
#define FALL_BASELINE_ALPHA 0.05f /* Track the stationary acceleration vector independently of pose. */
#define IMU_STALE_MS  60U /* Maximum usable inertial age. */
#define BARO_STALE_MS 240U /* Maximum usable pressure age. */
#define GPS_STALE_MS 3000U /* Maximum usable GPS data or sentence age. */
#define GPS_SATELLITES_STALE_MS 10000U /* GSV may be sent less often than position reports. */
#define MAG_STREAM_STALE_MS 100U /* Maximum age for a recent magnetic sample. */
#define PPG_STREAM_STALE_MS 200U /* Maximum age for a recent raw optical sample. */
#define DIRECTION_MIN_STEPS 3U /* Minimum phase samples on a calibrated mount. */
#define DIRECTION_MIN_G 0.05f /* Minimum mean absolute forward-axis acceleration. */

/* ============================================================
   1. CONFIGURATION AND THRESHOLDS

   These are initial experimental values.
   Tune them using actual sensor readings.

   accel_rms_g  : Dynamic acceleration RMS in g (gravity removed)
   impact_peak_g: Peak dynamic acceleration in g
   cadence_spm  : Steps per minute
   altitude_rate_mps: Positive = ascending, negative = descending
   direction_score: Normalized value from -1 to +1
   ============================================================ */


/* ---------- STILLNESS THRESHOLDS ---------- */

#define STILL_ACCEL_ENTER 0.14f /* Allow the measured ~0.11 g resting offset. */
#define STILL_ACCEL_EXIT 0.18f

#define STILL_CADENCE_ENTER 8.0f
#define STILL_CADENCE_EXIT 15.0f


/* ---------- WALKING THRESHOLDS ---------- */

#define WALK_CADENCE_ENTER 35.0f
#define WALK_CADENCE_EXIT 25.0f

#define GAIT_ACCEL_MIN 0.04f


/* ---------- RUNNING THRESHOLDS ---------- */

#define RUN_CADENCE_ENTER 110.0f
#define RUN_CADENCE_EXIT 95.0f

#define RUN_IMPACT_ENTER 0.45f
#define RUN_IMPACT_EXIT 0.35f


/* ---------- ALTITUDE THRESHOLDS ---------- */

#define LEVEL_ALTITUDE_MAX 0.05f
#define LEVEL_ALTITUDE_EXIT 0.055f

#define STAIR_ALTITUDE_ENTER 0.06f /* Absolute vertical speed in m/s to enter. */
#define STAIR_ALTITUDE_EXIT 0.04f  /* Absolute vertical speed in m/s to remain. */


/* ---------- DIRECTION THRESHOLDS ---------- */

#define DIR_ENTER_THRESHOLD 0.35f
#define DIR_EXIT_THRESHOLD 0.20f


/* ---------- DWELL TIMES ---------- */

#define ACTIVITY_DWELL_MS 1000
#define UNKNOWN_DWELL_MS 800

#define DIRECTION_DWELL_MS 500

#define INVALID_TIMEOUT_MS 1000


/* ============================================================
   1. THRESHOLDS AND CONFIGURATION

   All thresholds are initial estimates.
   Tune using sensor readings and controlled experiments.

   accel_mag_g       : Total acceleration magnitude (g)
   jerk_g_per_s      : Rate of change of acceleration (g/s)
   gyro_mag_dps      : Angular velocity magnitude (degrees/s)
   tilt_change_deg   : Change in body orientation (degrees)
   motion_rms_g      : Dynamic acceleration RMS (g)
   altitude_m        : Estimated altitude (m)
   pulse_bpm         : Heart rate (BPM)
   ============================================================ */


/* ---------- IMPACT DETECTION ---------- */

#define IMPACT_CANDIDATE_G 2.7f
#define VERIFY_IMPACT_PEAK_G 1.8f


/* ---------- FREEFALL DETECTION ---------- */

#define FREEFALL_ACCEL_MAX_G 0.55f
#define FREEFALL_MIN_DWELL_MS 80


/* ---------- JERK DETECTION ---------- */

#define JERK_CANDIDATE_G_PER_S 18.0f
#define HARD_JOLT_JERK_G_PER_S 30.0f
#define HARD_JOLT_MIN_ACCEL_G 1.2f


/* ---------- ROTATION AND TILT ---------- */

#define GYRO_CORROBORATION_DPS 180.0f
#define TILT_CHANGE_THRESHOLD_DEG 45.0f


/* ---------- POST-EVENT MOTION ---------- */

#define MOTION_CORROBORATION_RMS_G 0.30f

#define STILLNESS_ENTER_RMS_G 0.06f
#define STILLNESS_EXIT_RMS_G 0.12f
#define FALL_REST_ACCEL_TOL_G 0.25f
#define FALL_STILL_GYRO_DPS 12.0f
#define FALL_MOVING_GYRO_DPS 24.0f


/* ---------- TIMING ---------- */

#define IMPACT_VERIFY_WINDOW_MS 1200

#define POST_IMPACT_STILLNESS_MS 6000U

#define INACTIVITY_TIMEOUT_MS 12000U

#define MOTION_RESUME_DWELL_MS 1200U


/* ---------- BMP280 SUPPORT ---------- */

#define ALTITUDE_CHANGE_SUPPORT_M 0.50f


/* ---------- MAX30102 SUPPORT ---------- */

#define PULSE_MIN_BPM 40.0f
#define PULSE_MAX_BPM 200.0f

#define PULSE_CHANGE_SUPPORT_BPM 25.0f

#define PULSE_BASELINE_ALPHA 0.02f


#endif
