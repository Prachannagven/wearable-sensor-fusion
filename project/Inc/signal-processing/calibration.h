#ifndef CALIBRATION_H
#define CALIBRATION_H

#include "app_types.h"

#ifdef __cplusplus
extern "C" {
#endif

/* Caller-owned extrema in microtesla, in the magnetometer's native axes. */
typedef struct {
    Vec3f_t minimum_uT;
    Vec3f_t maximum_uT;
    bool has_samples;
} MagCalibration_t;

/* Zero-initialize before collecting a new rotating-device calibration set.
 * Submit each fresh, factory-adjusted magnetic sample once. */
void Calibration_MagAccumulate(MagCalibration_t *cal, const IMU_Data_t *sample);
/* Computes the midpoint bias in microtesla. Calibrated samples subtract this bias.
 * The caller determines whether the collected orientations cover all three axes. */
bool Calibration_MagGetBias(const MagCalibration_t *cal, Vec3f_t *bias_uT);

/* Timestamped stationary gyro bias and gravity reference estimation remain pending. */

#ifdef __cplusplus
}
#endif

#endif /* CALIBRATION_H */
