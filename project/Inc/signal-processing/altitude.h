#ifndef ALTITUDE_H
#define ALTITUDE_H
#include "app_types.h"
#include "signal-processing/filters.h"

#define ALTITUDE_HISTORY_SIZE 128U
typedef struct {
    Ema pressure;
    float reference_pa, height_m, delta_m, rate_m_s, height_per_step_m;
    uint32_t timestamp_ms, window_ms, step_delta;
    uint8_t head, count;
    bool valid, trend_valid;
    struct {float height_m; uint32_t time_ms, steps;} history[ALTITUDE_HISTORY_SIZE];
} Altitude_t;

void Altitude_Init(Altitude_t *a, uint32_t window_ms);
/* Returns meters for pressures in the BMP280 operating range (30-110 kPa). */
float Altitude_Relative(float pressure_pa, float reference_pa);
/* Feed each pressure conversion once, with the cumulative step count at acquisition. */
void Altitude_Update(Altitude_t *a, const BMP280_Data_t *sample, uint32_t steps);
#endif
