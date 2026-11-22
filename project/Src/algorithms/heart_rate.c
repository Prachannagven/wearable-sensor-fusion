#include "algorithms/heart_rate.h"
#include "algorithms/filters.h"
#include "thresholds.h"
#include <math.h>

void heart_expire(HeartRate *h, uint32_t now)
{
    if (h->initialized && now - h->sample_ms >= PPG_STALE_MS) {
        *h = (HeartRate){0};
    } else if (h->has_beat && now - h->beat_ms > PPG_MAX_BEAT_MS) {
        h->has_beat = h->valid = false;
        h->good_intervals = 0u;
    }
}

void heart_update(HeartRate *h, const PpgSample *sample)
{
    if (!sample->time.valid) return;
    uint32_t now = sample->time.ms;
    heart_expire(h, now);
    if (sample->ir < PPG_MIN_DC || sample->ir > PPG_MAX_DC) {
        *h = (HeartRate){0};
        return;
    }
    h->sample_ms = now;
    if (!h->initialized) {
        h->dc = sample->ir;
        h->initialized = true;
        return;
    }
    h->dc = filter_iir(h->dc, sample->ir, PPG_DC_ALPHA);
    float previous = h->ac;
    h->ac = filter_iir(h->ac, (float)sample->ir - h->dc, PPG_AC_ALPHA);
    if (h->ac > previous) {
        h->rising = true;
        h->peak = h->ac;
        return;
    }
    bool peak = h->rising && h->peak >= PPG_MIN_AC;
    h->rising = false;
    if (!peak) return;
    uint32_t interval = now - h->beat_ms;
    if (h->has_beat && interval < PPG_MIN_BEAT_MS) return;
    if (h->has_beat) {
        float dt = (float)interval;
        if (h->good_intervals && fabsf(dt - h->interval) <= h->interval * PPG_MAX_INTERVAL_ERROR) {
            if (h->good_intervals < PPG_MIN_GOOD_INTERVALS) ++h->good_intervals;
            h->interval = filter_iir(h->interval, dt, STEP_CADENCE_ALPHA);
        } else {
            h->interval = dt;
            h->good_intervals = 1u;
        }
        h->valid = h->good_intervals >= PPG_MIN_GOOD_INTERVALS;
        if (h->valid) h->bpm = 60000.0f / h->interval;
    }
    h->has_beat = true;
    h->beat_ms = now;
}
