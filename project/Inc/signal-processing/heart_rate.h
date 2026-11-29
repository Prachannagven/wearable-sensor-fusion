#ifndef HEART_RATE_H
#define HEART_RATE_H
#include "signal-processing/ppg_filter.h"

typedef struct {
    PpgFilter_t ppg;
    BpmFilter_t average;
    HeartRate_t result;
    uint32_t last_sample_ms, last_beat_ms;
    float previous;
    bool have_sample, have_beat, rising;
} HeartRateEstimator_t;

void HeartRate_Init(HeartRateEstimator_t *h);
void HeartRate_Update(HeartRateEstimator_t *h, const PPG_Data_t *sample, bool contact);
#endif
