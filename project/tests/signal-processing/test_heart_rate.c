#include "signal-processing/heart_rate.h"
#include <assert.h>
#include <math.h>

int main(void) {
    HeartRateEstimator_t h;
    HeartRate_Init(&h);
    PPG_Data_t p = {.valid = true};
    for (unsigned i = 0; i < 1800U; ++i) {
        p.ir = (uint32_t)(40000.0f + 500.0f*sinf(6.2831853f*1.2f*i/100.0f));
        p.timestamp_ms = UINT32_MAX - 1000U + 10U*i;
        HeartRate_Update(&h, &p, true);
    }
    assert(h.result.valid && h.result.bpm >= 71U && h.result.bpm <= 73U);
    assert(h.result.signal_quality_pct > 30U);
    HeartRate_Update(&h, &p, false);
    assert(!h.result.valid);
}
