#ifndef FEATURE_EXTRACTION_H
#define FEATURE_EXTRACTION_H
#include "signal-processing/imu_filter.h"

#define MOTION_WINDOW_CAPACITY 224U
#define MOTION_WINDOW_MS 2000U

typedef struct {
    float magnitude, dynamic, gyro, pitch, roll_y, roll_z;
    uint32_t timestamp_ms;
} MotionWindowSample_t;

typedef struct {
    MotionWindowSample_t samples[MOTION_WINDOW_CAPACITY];
    uint16_t head, count;
    uint32_t timestamp_ms, overruns;
    float vertical_g, forward_g, dynamics_g;
} FeatureWindow_t;

/* Push once per fused sample. Evaluate the trailing time window on demand. */
void Features_Push(FeatureWindow_t *w, const ImuFilterOutput_t *sample);
bool Features_Evaluate(FeatureWindow_t *w, uint32_t now, MotionFeatures_t *out);
#endif
