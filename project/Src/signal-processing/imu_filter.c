#include "signal-processing/imu_filter.h"
#include "signal-processing/orientation.h"
#include "thresholds.h"

#include <math.h>
#include <stddef.h>


#define DEG_TO_RAD 0.01745329252f

static float magnitude(Vec3f_t v) {
    return sqrtf(v.x*v.x + v.y*v.y + v.z*v.z);
}

static bool finite_vector(Vec3f_t v) {
    return isfinite(v.x) && isfinite(v.y) && isfinite(v.z);
}

static void reset_history(ImuFilter_t *f, Vec3f_t accel) {
    for (unsigned i = 0; i < 6; ++i) MovAvg_Init(&f->average[i], 5U);
    for (unsigned i = 0; i < 3; ++i) Ema_Init(&f->impact[i], 0.6f);
    Madgwick_Init(&f->orientation_filter, IMU_MADGWICK_BETA, accel.x, accel.y, accel.z);
    f->previous_impact_g = -1.0f;
    f->mag_locked = false;
    f->mag_correction_s = 0.0f;
}

void ImuFilter_Init(ImuFilter_t *filter) {
    if (filter != NULL) *filter = (ImuFilter_t){0};
}

static void calibrate(ImuFilter_t *f, const IMU_Data_t *s) {
    if (f->cal_count == 0U) f->cal_reference = s->accel_g;
    const Vec3f_t change = {s->accel_g.x - f->cal_reference.x,
                            s->accel_g.y - f->cal_reference.y,
                            s->accel_g.z - f->cal_reference.z};
    if (fabsf(magnitude(s->accel_g) - 1.0f) > IMU_CAL_ACCEL_TOL_G ||
        magnitude(s->gyro_dps) > IMU_CAL_GYRO_MAX_DPS ||
        magnitude(change) > IMU_CAL_DELTA_G) {
        f->cal_count = 0U;
        for (unsigned i = 0; i < 6; ++i) f->cal_sum[i] = 0.0;
        return;
    }
    const float axes[] = {s->accel_g.x, s->accel_g.y, s->accel_g.z,
                          s->gyro_dps.x, s->gyro_dps.y, s->gyro_dps.z};
    for (unsigned i = 0; i < 6; ++i) f->cal_sum[i] += axes[i];
    if (++f->cal_count < IMU_CAL_SAMPLES) return;

    const Vec3f_t gravity = {(float)(f->cal_sum[0] / IMU_CAL_SAMPLES),
                             (float)(f->cal_sum[1] / IMU_CAL_SAMPLES),
                             (float)(f->cal_sum[2] / IMU_CAL_SAMPLES)};
    const float norm = magnitude(gravity);
    f->resting_gravity = (Vec3f_t){gravity.x/norm, gravity.y/norm, gravity.z/norm};
    f->gyro_bias_dps = (Vec3f_t){(float)(f->cal_sum[3] / IMU_CAL_SAMPLES),
                               (float)(f->cal_sum[4] / IMU_CAL_SAMPLES),
                               (float)(f->cal_sum[5] / IMU_CAL_SAMPLES)};
    reset_history(f, gravity);
    f->calibrated = true;
}

bool ImuFilter_Update(ImuFilter_t *f, const IMU_Data_t *s, ImuFilterOutput_t *out) {
    if (f == NULL || s == NULL || out == NULL || !s->valid ||
        !finite_vector(s->accel_g) || !finite_vector(s->gyro_dps)) return false;

    const uint32_t elapsed = s->timestamp_ms - f->last_sample_ms;
    if (f->have_sample && elapsed == 0U) return false;
    const bool gap = f->have_sample && elapsed > IMU_MAX_GAP_MS;
    if (gap && !f->calibrated) {
        const Vec3f_t mag_bias = f->mag_bias_uT;
        ImuFilter_Init(f);
        f->mag_bias_uT = mag_bias;
    }
    f->last_sample_ms = s->timestamp_ms;
    f->have_sample = true;
    if (!f->calibrated) {
        calibrate(f, s);
        return false;
    }
    if (gap) reset_history(f, s->accel_g);

    const Vec3f_t gyro = {s->gyro_dps.x - f->gyro_bias_dps.x,
                         s->gyro_dps.y - f->gyro_bias_dps.y,
                         s->gyro_dps.z - f->gyro_bias_dps.z};
    const float axes[] = {s->accel_g.x, s->accel_g.y, s->accel_g.z, gyro.x, gyro.y, gyro.z};
    float smoothed[6];
    for (unsigned i = 0; i < 6; ++i) smoothed[i] = MovAvg_Update(&f->average[i], axes[i]);
    const Vec3f_t accel = {smoothed[0], smoothed[1], smoothed[2]};
    const Vec3f_t impact = {Ema_Update(&f->impact[0], axes[0]),
                            Ema_Update(&f->impact[1], axes[1]),
                            Ema_Update(&f->impact[2], axes[2])};
    const float raw_g = magnitude(s->accel_g);
    const float dt = (float)elapsed * 0.001f;
    const bool derivative_valid = !gap && f->previous_impact_g >= 0.0f;
    const float impact_rate = derivative_valid ? (raw_g - f->previous_impact_g) / dt : 0.0f;
    f->previous_impact_g = raw_g;

    /* AK8963 Y and X correspond to MPU X and Y, and its Z points opposite. */
    const Vec3f_t mag = {s->mag_uT.y - f->mag_bias_uT.y,
                         s->mag_uT.x - f->mag_bias_uT.x,
                         f->mag_bias_uT.z - s->mag_uT.z};
    const bool fresh_mag = s->mag_valid && (s->timestamp_ms - s->mag_timestamp_ms) <= 30U;
    bool mag_used = false;
    const Vec3f_t rate = {gyro.x*DEG_TO_RAD, gyro.y*DEG_TO_RAD, gyro.z*DEG_TO_RAD};
    /* During large linear acceleration the gyro alone propagates the attitude. */
    const Vec3f_t fusion_accel = fabsf(raw_g - 1.0f) <= IMU_FUSION_ACCEL_TOL_G ? s->accel_g : (Vec3f_t){0};
    const bool orientation_ok = !gap && Madgwick_Update(&f->orientation_filter, rate, fusion_accel,
                                                           fresh_mag ? &mag : NULL, dt, &mag_used);
    if (mag_used) {
        f->last_mag_ms = s->timestamp_ms;
        f->mag_correction_s += dt;
        f->mag_locked = f->mag_correction_s >= 2.0f;
    } else if ((s->timestamp_ms - f->last_mag_ms) > 100U) {
        f->mag_locked = false;
        f->mag_correction_s = 0.0f;
    }
    Orientation_t orientation = Orientation_Extract(&f->orientation_filter, s->timestamp_ms,
                                                     f->mag_locked && orientation_ok);
    orientation.valid = orientation.quaternion_valid = orientation_ok;
    const Vec3f_t gravity = Orientation_Gravity(orientation.attitude);
    const float dot = gravity.x*f->resting_gravity.x + gravity.y*f->resting_gravity.y +
                      gravity.z*f->resting_gravity.z;
    *out = (ImuFilterOutput_t){
        .timestamp_ms = s->timestamp_ms,
        .accel_g = accel,
        .gyro_dps = gyro,
        .accel_magnitude_g = magnitude(accel),
        .impact_magnitude_g = magnitude(impact),
        .raw_accel_magnitude_g = raw_g,
        .impact_magnitude_rate_g_s = impact_rate,
        .jerk_valid = derivative_valid,
        .orientation = orientation,
        .tilt_from_rest_deg = Orientation_TiltChange(dot)
    };
    return true;
}
