#include "signal-processing/orientation.h"
#include <assert.h>
#include <math.h>
#include <stddef.h>

int main(void) {
    MadgwickFilter filter;
    const Vec3f_t zero = {0};
    const Vec3f_t gravity = {0, 0, 1};
    const Vec3f_t field = {0, -42, 15};
    const Vec3f_t disturbance = {0, -420, 150};
    bool mag_used = true;
    Madgwick_Init(&filter, 0.2f, 0, 0, 1);
    assert(!Madgwick_Update(&filter, zero, gravity, &field, NAN, &mag_used));
    assert(!Madgwick_Update(&filter, zero, gravity, &field, 0.0f, NULL));
    assert(!Madgwick_Update(&filter, zero, gravity, &field, 0.1f, NULL));
    assert(Madgwick_Update(&filter, zero, zero, &field, 0.01f, &mag_used) && !mag_used);
    for (unsigned i = 0; i < 100U; ++i)
        assert(Madgwick_UpdateIMU(&filter, 0, 0, 1.5707963f, 0, 0, 1, 0.01f));
    Orientation_t o = Orientation_Extract(&filter, 0U, false);
    assert(!o.yaw_valid && fabsf(o.yaw_deg - 90.0f) < 0.01f);
    for (unsigned i = 0; i < 800U; ++i)
        assert(Madgwick_Update(&filter, zero, gravity, &field, 0.01f, &mag_used) && mag_used);
    o = Orientation_Extract(&filter, 0U, true);
    assert(fabsf(o.yaw_deg - 90.0f) < 0.5f);
    assert(Madgwick_Update(&filter, zero, gravity, &disturbance, 0.01f, &mag_used) && !mag_used);

    Madgwick_Init(&filter, 0.2f, 0, 0, 1);
    for (unsigned i = 0; i < 800U; ++i)
        assert(Madgwick_Update(&filter, zero, gravity, &field, 0.01f, &mag_used) && mag_used);
    o = Orientation_Extract(&filter, 0U, true);
    assert(fabsf(o.yaw_deg - 90.0f) < 1.0f);
    const Quat4f_t q = o.attitude;
    assert(fabsf(q.w*q.w + q.x*q.x + q.y*q.y + q.z*q.z - 1.0f) < 0.0001f);
}
