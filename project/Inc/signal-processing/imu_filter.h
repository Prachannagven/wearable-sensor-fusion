#ifndef IMU_FILTER_H
#define IMU_FILTER_H

#include "app_types.h"
#include "signal-processing/filters.h"

#define IMU_CAL_SAMPLES 500U  /* About five seconds of stationary samples at 100 Hz. */

typedef struct {
    uint32_t timestamp_ms;
    Vec3f_t accel_g;
    Vec3f_t gyro_dps;
    float accel_magnitude_g;
    float impact_magnitude_g;
    float raw_accel_magnitude_g;
    bool jerk_valid;
    float impact_magnitude_rate_g_s; /* Signed derivative of total impact magnitude. */
    Orientation_t orientation;
    float tilt_from_rest_deg;
} ImuFilterOutput_t;

typedef struct {
    double cal_sum[6];
    uint16_t cal_count;
    bool calibrated;
    Vec3f_t gyro_bias_dps;
    Vec3f_t resting_gravity;
    Vec3f_t cal_reference, mag_bias_uT;
    MovAvg average[6];
    Ema impact[3];
    MadgwickFilter orientation_filter;
    uint32_t last_sample_ms;
    float previous_impact_g;
    bool have_sample, mag_locked;
    uint32_t last_mag_ms;
    float mag_correction_s;
} ImuFilter_t;

/* Init starts a new stationary calibration. Feed fresh samples near 100 Hz.
 * Update returns true when it publishes an output. During calibration, on an
 * invalid sample, or on a duplicate timestamp, it leaves the output untouched. */
void ImuFilter_Init(ImuFilter_t *filter);
bool ImuFilter_Update(ImuFilter_t *filter, const IMU_Data_t *sample, ImuFilterOutput_t *output);

#endif /* IMU_FILTER_H */
