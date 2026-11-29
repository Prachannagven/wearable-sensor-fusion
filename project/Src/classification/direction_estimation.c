#include "classification/direction_estimation.h"
#include "app_config.h"
#include "thresholds.h"
#include <math.h>

void Direction_OnStep(DirectionEstimator_t *d, float forward_g, uint32_t now) {
    if (!isfinite(forward_g)) return;
    if (now - d->timestamp_ms > STEP_MAX_INTERVAL_MS) *d = (DirectionEstimator_t){0};
    const float sample = forward_g * APP_DIRECTION_POLARITY;
    d->timestamp_ms = now;
    if (d->steps == 0U) {
        d->mean = sample;
        d->magnitude = fabsf(sample);
    } else {
        d->mean += 0.35f * (sample - d->mean);
        d->magnitude += 0.35f * (fabsf(sample) - d->magnitude);
    }
    if (d->steps < UINT8_MAX) ++d->steps;
}

bool Direction_GetScore(const DirectionEstimator_t *d, uint32_t now, float *score) {
    *score = 0.0f;
    if (APP_DIRECTION_POLARITY == 0 || d->steps < DIRECTION_MIN_STEPS ||
        now - d->timestamp_ms > STEP_MAX_INTERVAL_MS || d->magnitude < DIRECTION_MIN_G) return false;
    *score = fmaxf(-1.0f, fminf(1.0f, d->mean/d->magnitude));
    return true;
}
