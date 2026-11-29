#include "signal-processing/heart_rate.h"
#include "thresholds.h"
#include <math.h>

void HeartRate_Init(HeartRateEstimator_t *h) {
    *h = (HeartRateEstimator_t){0};
    PpgFilter_Init(&h->ppg, 100.0f);
    BpmFilter_Init(&h->average);
}

void HeartRate_Update(HeartRateEstimator_t *h, const PPG_Data_t *s, bool contact) {
    const uint32_t elapsed = s->timestamp_ms - h->last_sample_ms;
    if (!s->valid || !contact) {
        if (h->have_sample) HeartRate_Init(h);
        return;
    }
    if (h->have_sample && elapsed == 0U) return;
    if (h->have_sample && elapsed > IMU_MAX_GAP_MS) HeartRate_Init(h);

    const PpgFilterOutput_t p = PpgFilter_Update(&h->ppg, s, contact);
    const uint32_t peak_ms = h->last_sample_ms;
    const uint32_t interval = peak_ms - h->last_beat_ms;
    const bool peak = h->rising && p.pulse_ac < h->previous &&
                      h->previous > fmaxf(PPG_AC_MIN_COUNTS, h->ppg.amplitude.y);
    h->rising = p.pulse_ac == h->previous ? h->rising : p.pulse_ac > h->previous;
    h->previous = p.pulse_ac;
    h->last_sample_ms = s->timestamp_ms;
    h->have_sample = true;
    if (!p.good) {
        h->have_beat = false;
        h->result.valid = false;
        h->result.signal_quality_pct = 0U;
        return;
    }
    h->result.signal_quality_pct = (uint8_t)fminf(100.0f, 20.0f*h->ppg.amplitude.y/PPG_AC_MIN_COUNTS);
    if (s->timestamp_ms - h->result.timestamp_ms > PPG_BEAT_MAX_MS) h->result.valid = false;
    if (!peak || (h->have_beat && interval < PPG_BEAT_MIN_MS)) return;
    if (h->have_beat && interval <= PPG_BEAT_MAX_MS) {
        float bpm;
        if (BpmFilter_Update(&h->average, 60000.0f/(float)interval, true, &bpm)) {
            h->result.bpm = (uint16_t)(bpm + 0.5f);
            h->result.timestamp_ms = peak_ms;
            h->result.valid = true;
        }
    }
    h->have_beat = true;
    h->last_beat_ms = peak_ms;
}
