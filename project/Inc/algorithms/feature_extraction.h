#ifndef ALGO_FEATURE_EXTRACTION_H
#define ALGO_FEATURE_EXTRACTION_H
#include "algorithms/filters.h"
#include "algorithms/orientation.h"
#include "algorithms/step_detection.h"
#include "thresholds.h"
typedef struct {
    float peak, pitch, forward;
} MotionBin;
typedef struct {
    RollingStats stats;
    float vertical_bins[MOTION_WINDOW];
    MotionBin bins[MOTION_WINDOW];
    float previous_g, vertical, jerk, peak, variance, rms, pitch_range, forward_mean;
    bool initialized, valid;
    uint32_t previous_ms, bin_ms;
} MotionFeatures;
void features_push(MotionFeatures *f, const ImuSample *imu, const Orientation *o, StepDetector *step);
void features_summarize(MotionFeatures *f);
#endif
