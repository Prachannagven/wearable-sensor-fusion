#include "signal-processing/step_detection.h"
#include "thresholds.h"
#include <math.h>

bool StepDetector_Update(StepDetector_t *s, float vertical_g, uint32_t now) {
    if (!isfinite(vertical_g) || (s->have_sample && now == s->last_sample_ms)) return false;
    if (!s->have_sample || now - s->last_sample_ms > IMU_MAX_GAP_MS) {
        Ema_Init(&s->vertical, 0.45f);
        Ema_Init(&s->cadence, 0.35f);
        s->have_step = s->rising = false;
        s->trough = s->previous = vertical_g;
        s->have_sample = true;
    }
    const uint32_t sample_ms = s->last_sample_ms;
    s->last_sample_ms = now;
    const float filtered = Ema_Update(&s->vertical, vertical_g);
    const uint32_t interval = sample_ms - s->last_step_ms;
    const bool peak = s->rising && filtered < s->previous &&
                      s->previous >= STEP_MIN_PEAK_G &&
                      s->previous - s->trough >= STEP_PROMINENCE_G;
    if (filtered > s->previous) s->rising = true;
    if (filtered < s->previous) {
        if (s->rising) s->trough = filtered;
        else s->trough = fminf(s->trough, filtered);
        s->rising = false;
    }
    s->previous = filtered;
    if (!peak || (s->have_step && interval < STEP_MIN_INTERVAL_MS)) return false;
    if (s->have_step && interval <= STEP_MAX_INTERVAL_MS) {
        (void)Ema_Update(&s->cadence, 60000.0f/(float)interval);
    } else {
        Ema_Init(&s->cadence, 0.35f);
    }
    s->last_step_ms = sample_ms;
    s->have_step = true;
    ++s->count;
    return true;
}

float StepDetector_Cadence(const StepDetector_t *s, uint32_t now) {
    return s->have_step && now - s->last_step_ms <= STEP_MAX_INTERVAL_MS ? s->cadence.y : 0.0f;
}
