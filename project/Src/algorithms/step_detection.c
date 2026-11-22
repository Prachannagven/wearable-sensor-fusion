#include "algorithms/step_detection.h"
#include "algorithms/filters.h"
#include "thresholds.h"

void step_expire(StepDetector *s, uint32_t now)
{
    if (s->has_step && now - s->last_ms > STEP_MAX_MS) s->cadence = 0.0f;
}

bool step_update(StepDetector *s, uint32_t ms, float vertical_g)
{
    step_expire(s, ms);
    if (!s->primed) {
        s->primed = true;
        s->signal = s->peak = s->trough = vertical_g;
        return false;
    }
    float previous = s->signal;
    s->signal = filter_iir(previous, vertical_g, STEP_ALPHA);
    if (s->signal > previous) {
        s->rising = true;
        s->peak = s->signal;
        return false;
    }
    if (!s->rising) {
        if (s->signal < s->trough) s->trough = s->signal;
        return false;
    }
    s->rising = false;
    float prominence = s->peak - s->trough;
    s->trough = s->signal;
    uint32_t elapsed = ms - s->last_ms;
    if (prominence < STEP_PROMINENCE_G || s->peak < STEP_PROMINENCE_G / 2.0f ||
        (s->has_step && elapsed < STEP_MIN_MS)) return false;
    if (s->has_step && elapsed <= STEP_MAX_MS) {
        float rate = 60000.0f / (float)elapsed;
        s->cadence = s->cadence > 0.0f ? filter_iir(s->cadence, rate, STEP_CADENCE_ALPHA) : rate;
        s->last_interval_ms = elapsed;
    } else {
        s->cadence = 0.0f;
        s->last_interval_ms = 0u;
    }
    s->last_ms = ms;
    s->has_step = true;
    ++s->count;
    return true;
}
