/* ppg_filter.h - MAX30102 IR signal cleanup + BPM sanity filter. Assumes 100 samples/s. */
#ifndef PPG_FILTER_H
#define PPG_FILTER_H
#include <stdint.h>
#include "filters.h"

#define PPG_FS_HZ          100.0f
#define PPG_FINGER_MIN_IR  30000.0f   /* below this = no finger / poor contact (tune) */
#define PPG_AMP_MIN        30.0f      /* min average |AC| for a usable pulse (tune)   */

typedef struct {
    Ema      dc;          /* slow baseline (~0.5 Hz) */
    MovAvg   smooth;      /* 4-point smoothing */
    Ema      lp;          /* ~4 Hz low-pass: pulse is 0.7-3.3 Hz, rest is noise */
    Ema      amp;         /* running average of |AC| */
    uint8_t  good;
} PpgFilter;

void  PpgFilter_Init(PpgFilter *f);
/* Returns AC pulse waveform (beats = positive peaks). *good = 1 if signal usable. */
float PpgFilter_Update(PpgFilter *f, uint32_t ir_raw, uint8_t *good);

typedef struct { Median5 med; float last; uint8_t rejects; } BpmFilter;
void  BpmFilter_Init(BpmFilter *f);
/* Feed each new BPM estimate. Returns filtered BPM, or 0 if nothing trustworthy yet. */
float BpmFilter_Update(BpmFilter *f, float bpm, uint8_t signal_good);

#endif
