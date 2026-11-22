#ifndef ALGO_STEP_DETECTION_H
#define ALGO_STEP_DETECTION_H
#include <stdbool.h>
#include <stdint.h>
typedef struct {
    float signal, peak, trough, cadence;
    uint32_t count, last_ms, last_interval_ms;
    bool rising, primed, has_step;
} StepDetector;
bool step_update(StepDetector *s, uint32_t ms, float vertical_g);
void step_expire(StepDetector *s, uint32_t now);
#endif
