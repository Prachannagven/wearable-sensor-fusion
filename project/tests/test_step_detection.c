#include "algorithms/step_detection.h"
#include <assert.h>
#include <math.h>

int main(void)
{
    StepDetector detector = {0};
    const float pi = 3.14159265f;
    uint32_t start = UINT32_MAX - 400u;
    for (uint32_t offset = 0; offset < 2500u; offset += 10u) {
        float input = 0.30f * sinf(2.0f * pi * (float)offset / 500.0f);
        (void)step_update(&detector, start + offset, input);
    }
    assert(detector.count == 5u);
    assert(fabsf(detector.cadence - 120.0f) < 1.0f);
    step_expire(&detector, start + 5000u);
    assert(detector.cadence == 0.0f);
    for (uint32_t offset = 5000u; offset < 6000u; offset += 10u) {
        (void)step_update(&detector, start + offset, 0.01f);
    }
    assert(detector.count == 5u);
    return 0;
}
