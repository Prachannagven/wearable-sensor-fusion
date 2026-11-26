#include "signal-processing/imu_filter.h"

#include <math.h>
#include <stddef.h>

#define RAD_TO_DEG 57.2957795f
#define DEG_TO_RAD 0.01745329252f
#define IMU_MAX_GAP_MS 50U

static float magnitude(Vec3f_t v) {
    return sqrtf(v.x * v.x + v.y * v.y + v.z * v.z);
}

static bool vector_is_finite(Vec3f_t v) {
    return isfinite(v.x) && isfinite(v.y) && isfinite(v.z);
}

static void reset_history(ImuFilter_t *filter, Vec3f_t accel_g) {
    for (unsigned i = 0; i < 6; ++i) {
        Median3_Init(&filter->median[i]);
        MovAvg_Init(&filter->average[i], 5);
    }
    for (unsigned i = 0; i < 3; ++i) Ema_Init(&filter->impact[i], 0.6f);
    Madgwick_Init(&filter->orientation_filter, 0.08f,
                  accel_g.x, accel_g.y, accel_g.z);
}

void ImuFilter_Init(ImuFilter_t *filter) {
    *filter = (ImuFilter_t){0};
}

static void calibrate(ImuFilter_t *filter, const IMU_Data_t *sample) {
    const float axes[] = {sample->accel_g.x, sample->accel_g.y, sample->accel_g.z,
                          sample->gyro_dps.x, sample->gyro_dps.y, sample->gyro_dps.z};
    for (unsigned i = 0; i < 6; ++i) filter->cal_sum[i] += axes[i];
    if (++filter->cal_count < IMU_CAL_SAMPLES) return;

    const Vec3f_t gravity = {
        (float)(filter->cal_sum[0] / IMU_CAL_SAMPLES),
        (float)(filter->cal_sum[1] / IMU_CAL_SAMPLES),
        (float)(filter->cal_sum[2] / IMU_CAL_SAMPLES)
    };
    const float norm = magnitude(gravity);
    if (!isfinite(norm) || norm < 0.5f) {
        ImuFilter_Init(filter);
        return;
    }

    filter->resting_gravity = (Vec3f_t){gravity.x / norm, gravity.y / norm, gravity.z / norm};
    filter->gyro_bias_dps = (Vec3f_t){
        (float)(filter->cal_sum[3] / IMU_CAL_SAMPLES),
        (float)(filter->cal_sum[4] / IMU_CAL_SAMPLES),
        (float)(filter->cal_sum[5] / IMU_CAL_SAMPLES)
    };
    reset_history(filter, gravity);
    filter->previous_impact_g = -1.0f;
    filter->calibrated = true;
}

bool ImuFilter_Update(ImuFilter_t *filter, const IMU_Data_t *sample, ImuFilterOutput_t *output) {
    if (filter == NULL || sample == NULL || output == NULL || !sample->valid ||
        !vector_is_finite(sample->accel_g) || !vector_is_finite(sample->gyro_dps)) {
        return false;
    }

    const uint32_t elapsed = sample->timestamp_ms - filter->last_sample_ms;
    if (filter->have_sample && elapsed == 0U) return false;
    const bool gap = filter->have_sample && elapsed > IMU_MAX_GAP_MS;
    if (gap && !filter->calibrated) ImuFilter_Init(filter);
    filter->last_sample_ms = sample->timestamp_ms;
    filter->have_sample = true;
    if (!filter->calibrated) {
        calibrate(filter, sample);
        return false;
    }
    if (gap) reset_history(filter, sample->accel_g);

    const float dt = gap ? 0.0f : (float)elapsed * 0.001f;
    const float axes[] = {
        sample->accel_g.x, sample->accel_g.y, sample->accel_g.z,
        sample->gyro_dps.x - filter->gyro_bias_dps.x,
        sample->gyro_dps.y - filter->gyro_bias_dps.y,
        sample->gyro_dps.z - filter->gyro_bias_dps.z
    };
    float smoothed[6];
    for (unsigned i = 0; i < 6; ++i) {
        smoothed[i] = MovAvg_Update(&filter->average[i], Median3_Update(&filter->median[i], axes[i]));
    }
    const Vec3f_t accel = {smoothed[0], smoothed[1], smoothed[2]};
    const Vec3f_t impact = {
        Ema_Update(&filter->impact[0], axes[0]),
        Ema_Update(&filter->impact[1], axes[1]),
        Ema_Update(&filter->impact[2], axes[2])
    };
    const float impact_g = magnitude(impact);
    const bool have_previous_impact = !gap && filter->previous_impact_g >= 0.0f;
    const float impact_rate = have_previous_impact ? (impact_g - filter->previous_impact_g) / dt : 0.0f;
    filter->previous_impact_g = impact_g;

    const bool orientation_ok = Madgwick_UpdateIMU(
        &filter->orientation_filter,
        smoothed[3] * DEG_TO_RAD, smoothed[4] * DEG_TO_RAD, smoothed[5] * DEG_TO_RAD,
        accel.x, accel.y, accel.z, dt);
    const float q0 = filter->orientation_filter.q0;
    const float q1 = filter->orientation_filter.q1;
    const float q2 = filter->orientation_filter.q2;
    const float q3 = filter->orientation_filter.q3;
    const float roll = atan2f(2.0f * (q0 * q1 + q2 * q3),
                              1.0f - 2.0f * (q1 * q1 + q2 * q2)) * RAD_TO_DEG;
    const float pitch = asinf(fmaxf(-1.0f, fminf(1.0f,
                              2.0f * (q0 * q2 - q3 * q1)))) * RAD_TO_DEG;
    const Vec3f_t estimated_gravity = {
        2.0f * (q1 * q3 - q0 * q2),
        2.0f * (q0 * q1 + q2 * q3),
        1.0f - 2.0f * (q1 * q1 + q2 * q2)
    };
    const float dot = estimated_gravity.x * filter->resting_gravity.x +
                      estimated_gravity.y * filter->resting_gravity.y +
                      estimated_gravity.z * filter->resting_gravity.z;
    *output = (ImuFilterOutput_t){
        .timestamp_ms = sample->timestamp_ms,
        .accel_g = accel,
        .gyro_dps = {smoothed[3], smoothed[4], smoothed[5]},
        .accel_magnitude_g = magnitude(accel),
        .impact_magnitude_g = impact_g,
        .impact_magnitude_rate_g_s = impact_rate,
        .orientation = {
            .timestamp_ms = sample->timestamp_ms,
            .pitch_deg = pitch,
            .roll_deg = roll,
            .attitude = {q0, q1, q2, q3},
            .valid = orientation_ok,
            .quaternion_valid = orientation_ok
        },
        .tilt_from_rest_deg = acosf(fmaxf(-1.0f, fminf(1.0f, dot))) * RAD_TO_DEG
    };
    return true;
}
