#ifndef PPG_FILTER_H
#define PPG_FILTER_H

#include "app_types.h"
#include "signal-processing/filters.h"

typedef struct {
    Ema baseline;
    MovAvg smooth;
    Ema low_pass;
    Ema amplitude;
} PpgFilter_t;

typedef struct {
    uint32_t timestamp_ms;
    float pulse_ac;
    bool good;
} PpgFilterOutput_t;

/* Feed one sample for each FIFO entry at the configured sample rate, in FIFO
 * order. Reinitialize after lost samples. Contact comes from the sensor driver. */
void PpgFilter_Init(PpgFilter_t *filter, float sample_rate_hz);
PpgFilterOutput_t PpgFilter_Update(PpgFilter_t *filter, const PPG_Data_t *sample, bool contact);

typedef struct {
    Median5 median;
    float last_bpm;
    uint8_t rejects;
} BpmFilter_t;

void BpmFilter_Init(BpmFilter_t *filter);
/* Feed a BPM estimate from a beat detector. False means the held result, if
 * any, could not be refreshed. */
bool BpmFilter_Update(BpmFilter_t *filter, float bpm, bool signal_good, float *filtered_bpm);

#endif /* PPG_FILTER_H */
