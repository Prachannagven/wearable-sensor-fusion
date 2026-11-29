#include "signal-processing/ppg_filter.h"
#include "thresholds.h"

#include <math.h>
#include <stddef.h>

void PpgFilter_Init(PpgFilter_t *filter, float sample_rate_hz) {
    Ema_Init(&filter->baseline, Ema_AlphaFromCutoff(0.5f, sample_rate_hz));
    MovAvg_Init(&filter->smooth, 4);
    Ema_Init(&filter->low_pass, Ema_AlphaFromCutoff(4.0f, sample_rate_hz));
    Ema_Init(&filter->amplitude, Ema_AlphaFromCutoff(0.16f, sample_rate_hz));
}

PpgFilterOutput_t PpgFilter_Update(PpgFilter_t *filter, const PPG_Data_t *sample, bool contact) {
    PpgFilterOutput_t output = {0};
    if (sample == NULL) return output;
    output.timestamp_ms = sample->timestamp_ms;
    if (!sample->valid) return output;

    const float ir = (float)sample->ir;
    const float baseline = Ema_Update(&filter->baseline, ir);
    const float inverted_ac = baseline - ir;
    output.pulse_ac = Ema_Update(&filter->low_pass, MovAvg_Update(&filter->smooth, inverted_ac));
    const float amplitude = Ema_Update(&filter->amplitude, fabsf(output.pulse_ac));
    output.good = contact && amplitude > PPG_AC_MIN_COUNTS && amplitude < PPG_AC_MAX_FRACTION * baseline;
    return output;
}

void BpmFilter_Init(BpmFilter_t *filter) {
    *filter = (BpmFilter_t){0};
    Ema_Init(&filter->average, 0.25f);
}

bool BpmFilter_Update(BpmFilter_t *filter, float bpm, bool signal_good, float *filtered_bpm) {
    *filtered_bpm = filter->last_bpm;
    if (!signal_good || !isfinite(bpm) || bpm < PPG_MIN_BPM || bpm > PPG_MAX_BPM) {
        filter->rejects = 0;
        return false;
    }

    /* Hold the estimate through three large jumps before accepting new input. */
    if (filter->last_bpm > 0.0f && fabsf(bpm - filter->last_bpm) > PPG_BPM_JUMP && filter->rejects < 3) {
        ++filter->rejects;
        return false;
    }
    filter->rejects = 0;
    filter->last_bpm = Ema_Update(&filter->average, bpm);
    *filtered_bpm = filter->last_bpm;
    return true;
}
