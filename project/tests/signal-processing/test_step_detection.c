#include "signal-processing/step_detection.h"
#include <assert.h>
#include <math.h>

int main(void) {
    StepDetector_t s = {0};
    uint32_t now = UINT32_MAX - 500U;
    for (unsigned i = 0; i < 500U; ++i, now += 10U) {
        const float signal = 0.24f * sinf(6.2831853f * (float)i / 50.0f);
        (void)StepDetector_Update(&s, signal, now);
        assert(!StepDetector_Update(&s, signal, now));
    }
    assert(s.count == 10U);
    assert(fabsf(StepDetector_Cadence(&s, now) - 120.0f) < 0.1f);
    assert(StepDetector_Cadence(&s, now + 2000U) == 0.0f);
}
