#include "algorithms/altitude.h"
#include "algorithms/filters.h"
#include <math.h>

float altitude_relative(float pressure_pa, float reference_pa)
{
    return 44330.0f * (1.0f - powf(pressure_pa / reference_pa, 0.19029495f));
}

void altitude_update(Altitude *a, const BaroSample *sample, uint32_t steps)
{
    if (!sample->time.valid || sample->pressure_pa <= 0.0f) return;
    uint32_t now = sample->time.ms;
    if (a->reference_pa <= 0.0f) a->reference_pa = sample->pressure_pa;
    float height = altitude_relative(sample->pressure_pa, a->reference_pa);
    a->height = a->valid ? filter_iir(a->height, height, ALT_FILTER_ALPHA) : height;
    a->valid = true;
    if (a->count && now - a->last_bin_ms < ALT_BIN_MS) return;
    if (a->count && now - a->last_bin_ms >= ALT_BIN_MS + BARO_STALE_MS) {
        a->head = a->count = 0;
        a->trend_valid = false;
    }
    AltitudeBin previous = a->bins[a->head];
    if (a->count == ALT_WINDOW) {
        a->delta = a->height - previous.height;
        a->steps = steps - previous.steps;
        a->trend = a->delta * 1000.0f / (float)(now - previous.ms);
        a->per_step = a->steps ? a->delta / (float)a->steps : 0.0f;
        a->trend_valid = true;
    } else {
        ++a->count;
    }
    a->bins[a->head] = (AltitudeBin){a->height, steps, now};
    a->head = (uint8_t)((a->head + 1u) % ALT_WINDOW);
    a->last_bin_ms = now;
}
