#include "algorithms/orientation.h"
#include "thresholds.h"
#include <math.h>

#define DEG_PER_RAD 57.2957795f

float vector_length(Vec3 v)
{
    return sqrtf(v.x * v.x + v.y * v.y + v.z * v.z);
}

static float wrap(float angle)
{
    if (angle > 180.0f) angle -= 360.0f;
    if (angle < -180.0f) angle += 360.0f;
    return angle;
}

void orientation_update(Orientation *o, const ImuSample *imu)
{
    if (!imu->time.valid) return;
    Vec3 a = imu->accel;
    o->magnitude = vector_length(a);
    o->gyro_magnitude = vector_length(imu->gyro);
    uint32_t elapsed = imu->time.ms - o->time.ms;
    float pitch_accel = atan2f(-a.x, sqrtf(a.y * a.y + a.z * a.z)) * DEG_PER_RAD;
    float roll_accel = atan2f(a.y, a.z) * DEG_PER_RAD;
    if (!o->time.valid || elapsed > IMU_STALE_MS) {
        o->pitch = pitch_accel;
        o->roll = roll_accel;
    } else if (elapsed) {
        float dt = (float)elapsed * 0.001f;
        o->pitch = wrap(o->pitch + imu->gyro.y * dt);
        o->roll = wrap(o->roll + imu->gyro.x * dt);
        if (fabsf(o->magnitude - 1.0f) < ORIENTATION_GRAVITY_ERROR_G) {
            float weight = dt / (ORIENTATION_TAU_S + dt);
            o->pitch = wrap(o->pitch + weight * wrap(pitch_accel - o->pitch));
            o->roll = wrap(o->roll + weight * wrap(roll_accel - o->roll));
        }
    }
    float p = o->pitch / DEG_PER_RAD, r = o->roll / DEG_PER_RAD;
    float cp = cosf(p);
    o->gravity = (Vec3){-sinf(p), sinf(r) * cp, cosf(r) * cp};
    o->time = imu->time;
}
