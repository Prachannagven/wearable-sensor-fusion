#include "signal-processing/feature_extraction.h"
#include <assert.h>
#include <math.h>

int main(void) {
    FeatureWindow_t w = {0};
    MotionFeatures_t motion = {0};
    ImuFilterOutput_t s = {.orientation = {.attitude = {1,0,0,0}, .valid = true}};
    for (unsigned i = 0; i < 210U; ++i) {
        s.timestamp_ms = i * 10U;
        s.accel_g.z = s.accel_magnitude_g = i % 2U == 0U ? 1.2f : 0.8f;
        Features_Push(&w, &s);
    }
    assert(Features_Evaluate(&w, 2100U, &motion) && motion.motion_valid);
    assert(fabsf(motion.accel_rms_g - 0.2f) < 0.001f);
    assert(fabsf(motion.accel_variance_g2 - 0.04f) < 0.001f);
    assert(fabsf(w.vertical_g + 0.2f) < 0.001f);
    assert(!Features_Evaluate(&w, 2200U, &motion) && !motion.motion_valid);
}
