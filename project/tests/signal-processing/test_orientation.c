#include "signal-processing/orientation.h"
#include <assert.h>
#include <math.h>

int main(void) {
    MadgwickFilter filter;
    const Vec3f_t g = {-0.5f, 0.5f, 0.70710678f};
    Madgwick_Init(&filter, 0.08f, g.x, g.y, g.z);
    const Orientation_t o = Orientation_Extract(&filter, 42U, false);
    assert(o.valid && o.timestamp_ms == 42U && !o.yaw_valid);
    assert(fabsf(o.pitch_deg - 30.0f) < 0.001f);
    assert(fabsf(o.roll_deg - 35.26439f) < 0.001f);
    const Vec3f_t predicted = Orientation_Gravity(o.attitude);
    assert(fabsf(g.x-predicted.x) < 0.0001f);
    assert(fabsf(g.y-predicted.y) < 0.0001f);
    assert(fabsf(g.z-predicted.z) < 0.0001f);
}
