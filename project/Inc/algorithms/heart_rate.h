#ifndef ALGO_HEART_RATE_H
#define ALGO_HEART_RATE_H
#include "app_types.h"
typedef struct {
    float dc, ac, peak, interval, bpm;
    uint32_t sample_ms, beat_ms;
    unsigned good_intervals;
    bool initialized, rising, has_beat, valid;
} HeartRate;
void heart_update(HeartRate *h, const PpgSample *sample);
void heart_expire(HeartRate *h, uint32_t now);
#endif
