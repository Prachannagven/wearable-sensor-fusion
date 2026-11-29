#include "signal-processing/altitude.h"
#include <assert.h>
#include <math.h>

int main(void) {
    Altitude_t a;
    Altitude_Init(&a, 2000U);
    assert(fabsf(Altitude_Relative(101325.0f, 101325.0f)) < 0.001f);
    assert(Altitude_Relative(100000.0f, 101325.0f) > 100.0f);
    assert(isnan(Altitude_Relative(0.0f, 101325.0f)));
    for (unsigned p = 30000U; p <= 110000U; p += 1000U) {
        for (unsigned ref = 30000U; ref <= 110000U; ref += 1000U) {
            const double expected = 44330.0 * (1.0 - pow((double)p/ref, 0.19029496));
            assert(fabs(Altitude_Relative((float)p, (float)ref) - expected) < 0.025);
        }
    }
    BMP280_Data_t s = {.valid = true};
    for (unsigned i = 0; i < 120U; ++i) {
        s.timestamp_ms = UINT32_MAX - 200U + 40U*i;
        s.pressure_pa = 101325.0f - (float)i * 0.1f;
        Altitude_Update(&a, &s, i / 20U);
    }
    assert(a.trend_valid && a.rate_m_s > 0.18f && a.rate_m_s < 0.24f);
    assert(a.step_delta == 2U && a.height_per_step_m > 0.1f);
    s.timestamp_ms += 5000U;
    Altitude_Update(&a, &s, 8U);
    assert(a.valid && !a.trend_valid);
}
