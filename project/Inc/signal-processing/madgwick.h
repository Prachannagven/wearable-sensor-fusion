#ifndef MADGWICK_H
#define MADGWICK_H

#include "app_types.h"

/* Unit quaternion rotates sensor vectors into the reference frame (+Z up).
 * Gyro inputs are rad/s, acceleration is in g, dt is positive seconds.
 * Beta is the gradient correction rate. Invalid magnetic data selects IMU mode. */
typedef struct {
    float beta;
    float q0, q1, q2, q3;
} MadgwickFilter;

void Madgwick_Init(MadgwickFilter *f, float beta, float ax, float ay, float az);
bool Madgwick_UpdateIMU(MadgwickFilter *f, float gx, float gy, float gz,
                        float ax, float ay, float az, float dt);
bool Madgwick_Update(MadgwickFilter *f, Vec3f_t gyro, Vec3f_t accel,
                     const Vec3f_t *mag, float dt, bool *mag_used);
#endif
