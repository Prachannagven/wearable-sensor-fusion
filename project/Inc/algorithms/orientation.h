#ifndef ALGO_ORIENTATION_H
#define ALGO_ORIENTATION_H
#include "app_types.h"
typedef struct {
    float pitch, roll, magnitude, gyro_magnitude;
    Vec3 gravity;
    SampleTime time;
} Orientation;
float vector_length(Vec3 v);
void orientation_update(Orientation *o, const ImuSample *imu);
#endif
