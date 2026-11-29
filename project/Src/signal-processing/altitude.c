#include "signal-processing/altitude.h"
#include <math.h>

void Altitude_Init(Altitude_t *a, uint32_t window_ms) {
    *a = (Altitude_t){.window_ms = window_ms == 0U ? 2000U : window_ms};
    Ema_Init(&a->pressure, 0.25f);
}

float Altitude_Relative(float pressure_pa, float reference_pa) {
    if (!(pressure_pa >= 30000.0f && pressure_pa <= 110000.0f &&
          reference_pa >= 30000.0f && reference_pa <= 110000.0f)) return NAN;
    /* ln(p/p0) = 2 atanh(x). Here |x| <= 4/7 across the BMP280 range.
       Evaluate 1 - exp(t) directly to preserve small height changes. */
    const float x = (pressure_pa - reference_pa)/(pressure_pa + reference_pa);
    const float x2 = x*x;
    float power = x, sum = x;
    for (unsigned term = 3U; term <= 21U; term += 2U) {
        power *= x2;
        sum += power/(float)term;
    }
    const float t = 2.0f * 0.19029496f * sum;
    const float series = 1.0f + t*(0.5f + t*(1.0f/6.0f + t*(1.0f/24.0f +
                         t*(1.0f/120.0f + t*(1.0f/720.0f + t/5040.0f)))));
    return -44330.0f * t * series;
}

void Altitude_Update(Altitude_t *a, const BMP280_Data_t *s, uint32_t steps) {
    if (!s->valid || !(s->pressure_pa >= 30000.0f && s->pressure_pa <= 110000.0f)) return;
    const uint32_t now = s->timestamp_ms;
    if (a->valid && now == a->timestamp_ms) return;
    if (a->valid && now - a->timestamp_ms > a->window_ms) {
        a->head = a->count = 0U;
        Ema_Init(&a->pressure, 0.25f);
    }
    const float pressure = Ema_Update(&a->pressure, s->pressure_pa);
    if (a->reference_pa == 0.0f) a->reference_pa = pressure;
    a->height_m = Altitude_Relative(pressure, a->reference_pa);
    a->valid = true;
    a->timestamp_ms = now;
    a->trend_valid = false;
    for (unsigned i = 1U; i <= a->count; ++i) {
        const unsigned idx = (a->head + ALTITUDE_HISTORY_SIZE - i) % ALTITUDE_HISTORY_SIZE;
        const uint32_t age = now - a->history[idx].time_ms;
        if (age < a->window_ms) continue;
        if (age - a->window_ms > a->window_ms/4U) break;
        a->delta_m = a->height_m - a->history[idx].height_m;
        a->rate_m_s = a->delta_m * 1000.0f/(float)age;
        a->step_delta = steps - a->history[idx].steps;
        a->height_per_step_m = a->step_delta ? a->delta_m/(float)a->step_delta : 0.0f;
        a->trend_valid = true;
        break;
    }
    a->history[a->head].height_m = a->height_m;
    a->history[a->head].time_ms = now;
    a->history[a->head].steps = steps;
    a->head = (a->head + 1U) % ALTITUDE_HISTORY_SIZE;
    if (a->count < ALTITUDE_HISTORY_SIZE) ++a->count;
}
