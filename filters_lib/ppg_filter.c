#include "ppg_filter.h"
#include <math.h>

void PpgFilter_Init(PpgFilter *f)
{
    Ema_Init(&f->dc, Ema_AlphaFromCutoff(0.5f, PPG_FS_HZ));
    MovAvg_Init(&f->smooth, 4);
    Ema_Init(&f->lp, Ema_AlphaFromCutoff(4.0f, PPG_FS_HZ));
    Ema_Init(&f->amp, 0.01f);
    f->good = 0;
}

float PpgFilter_Update(PpgFilter *f, uint32_t ir_raw, uint8_t *good)
{
    float x = (float)ir_raw;
    float dc = Ema_Update(&f->dc, x);
    float ac = -(x - dc);                    /* IR drops when blood volume rises -> invert */
    ac = Ema_Update(&f->lp, MovAvg_Update(&f->smooth, ac));
    float amp = Ema_Update(&f->amp, fabsf(ac));

    f->good = (x > PPG_FINGER_MIN_IR) && (amp > PPG_AMP_MIN) && (amp < 0.1f * dc);
    if (good) *good = f->good;
    return ac;
}

void BpmFilter_Init(BpmFilter *f) { Median5_Init(&f->med); f->last = 0.0f; f->rejects = 0; }

float BpmFilter_Update(BpmFilter *f, float bpm, uint8_t signal_good)
{
    if (!signal_good || bpm < 40.0f || bpm > 200.0f) return f->last;   /* hold last value */

    /* reject sudden jumps (> 25 BPM); accept after 3 in a row (real change) */
    if (f->last > 0.0f && fabsf(bpm - f->last) > 25.0f && f->rejects < 3) {
        f->rejects++;
        return f->last;
    }
    f->rejects = 0;
    f->last = Median5_Update(&f->med, bpm);
    return f->last;
}
