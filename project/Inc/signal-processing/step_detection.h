#ifndef STEP_DETECTION_H
#define STEP_DETECTION_H
#include "app_types.h"
#include "signal-processing/filters.h"

typedef struct {
    Ema vertical, cadence;
    float previous, trough;
    uint32_t last_step_ms, last_sample_ms, count;
    bool rising, have_step, have_sample;
} StepDetector_t;

/* Update on a fresh gravity-removed vertical sample. Return true for a new step. */
bool StepDetector_Update(StepDetector_t *s, float vertical_g, uint32_t now);
float StepDetector_Cadence(const StepDetector_t *s, uint32_t now);
#endif
