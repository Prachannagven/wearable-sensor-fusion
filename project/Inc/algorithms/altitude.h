#ifndef ALGO_ALTITUDE_H
#define ALGO_ALTITUDE_H
#include "app_types.h"
#include "thresholds.h"
typedef struct { float height; uint32_t steps, ms; } AltitudeBin;
typedef struct {
    float reference_pa, height, delta, trend, per_step;
    uint32_t steps, last_bin_ms;
    uint8_t head, count;
    bool valid, trend_valid;
    AltitudeBin bins[ALT_WINDOW];
} Altitude;
float altitude_relative(float pressure_pa, float reference_pa);
void altitude_update(Altitude *a, const BaroSample *sample, uint32_t steps);
#endif
