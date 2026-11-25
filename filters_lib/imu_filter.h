/* imu_filter.h - MPU6050 calibration + filtering pipeline.
 * Feed it samples in physical units (g, deg/s) at IMU_FS_HZ (100 Hz). */
#ifndef IMU_FILTER_H
#define IMU_FILTER_H
#include <stdint.h>
#include "filters.h"

#define IMU_FS_HZ        100.0f
#define IMU_CAL_SAMPLES  500        /* ~5 s at 100 Hz */
#define IMU_MA_LEN       5          /* moving-average length */

typedef struct { float ax, ay, az, gx, gy, gz; } ImuSample;   /* g, deg/s */

typedef struct {
    /* Smoothed (median3 -> moving average 5): use for steps, cadence, classification */
    float ax, ay, az, gx, gy, gz;
    float a_mag;          /* |a| smoothed, g */
    /* Lightly filtered (fast EMA only): use for fall impact / jerk */
    float a_mag_fall;     /* g */
    float jerk_fall;      /* g/s */
    /* Orientation */
    float roll, pitch;    /* deg, complementary filter */
    float tilt;           /* deg away from the calibrated resting orientation */
} ImuOut;

typedef struct {
    /* calibration */
    uint16_t cal_count;
    double   cal_sum[6];
    float    gyro_off[3];
    float    ref_g[3];          /* unit gravity vector at rest */
    uint8_t  calibrated;
    /* filters */
    Median3  med[6];
    MovAvg   ma[6];
    Ema      fall_ema[3];
    CompFilter c_roll, c_pitch;
    float    prev_fall_mag;
    uint8_t  have_prev;
} ImuFilter;

void    ImuFilter_Init(ImuFilter *f);
void    ImuFilter_StartCalibration(ImuFilter *f);       /* keep device still */
/* Returns 1 when calibration just finished, 0 while still collecting. */
uint8_t ImuFilter_CalibrateStep(ImuFilter *f, const ImuSample *s);
/* Call once per sample after calibration. */
void    ImuFilter_Process(ImuFilter *f, const ImuSample *s, ImuOut *out);

#endif
