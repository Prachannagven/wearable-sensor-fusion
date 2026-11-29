#ifndef ORIENTATION_H
#define ORIENTATION_H

#include "signal-processing/madgwick.h"

/* Convert a unit attitude to Euler angles and predicted sensor-frame gravity. */
Orientation_t Orientation_Extract(const MadgwickFilter *filter, uint32_t now,
                                  bool yaw_valid);
Vec3f_t Orientation_Gravity(Quat4f_t q);
/* Included angle from the dot product of two unit gravity vectors, in degrees. */
float Orientation_TiltChange(float gravity_dot);
#endif
