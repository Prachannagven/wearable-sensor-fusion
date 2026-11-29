#include "signal-processing/orientation.h"
#include <math.h>

Vec3f_t Orientation_Gravity(Quat4f_t q) {
    return (Vec3f_t){2.0f * (q.x*q.z - q.w*q.y),
                     2.0f * (q.w*q.x + q.y*q.z),
                     1.0f - 2.0f * (q.x*q.x + q.y*q.y)};
}

Orientation_t Orientation_Extract(const MadgwickFilter *filter, uint32_t now,
                                  bool yaw_valid) {
    const Quat4f_t q = {filter->q0, filter->q1, filter->q2, filter->q3};
    const float degrees = 57.2957795f;
    const Vec3f_t gravity = Orientation_Gravity(q);
    return (Orientation_t){
        .timestamp_ms = now,
        .attitude = q,
        .roll_deg = atan2f(gravity.y, gravity.z) * degrees,
        .pitch_deg = atan2f(-gravity.x, sqrtf(gravity.y*gravity.y + gravity.z*gravity.z)) * degrees,
        .yaw_deg = atan2f(2.0f * (q.w*q.z + q.x*q.y),
                          1.0f - 2.0f * (q.y*q.y + q.z*q.z)) * degrees,
        .valid = true,
        .quaternion_valid = true,
        .yaw_valid = yaw_valid
    };
}

float Orientation_TiltChange(float gravity_dot) {
    return atan2f(sqrtf(fmaxf(0.0f, 1.0f - gravity_dot*gravity_dot)), gravity_dot) * 57.2957795f;
}
