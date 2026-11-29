#ifndef DIRECTION_ESTIMATION_H
#define DIRECTION_ESTIMATION_H
#include "app_types.h"

typedef struct {
    float mean, magnitude;
    uint32_t timestamp_ms;
    uint8_t steps;
} DirectionEstimator_t;

/* Evaluate phase-aligned acceleration at accepted steps, for a calibrated mount. */
void Direction_OnStep(DirectionEstimator_t *d, float forward_g, uint32_t now);
bool Direction_GetScore(const DirectionEstimator_t *d, uint32_t now, float *score);
#endif
