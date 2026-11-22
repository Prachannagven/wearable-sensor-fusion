#include "algorithms/feature_extraction.h"
#include <math.h>

void features_push(MotionFeatures *f, const ImuSample *imu, const Orientation *o, StepDetector *step)
{
    uint32_t now = imu->time.ms;
    uint32_t elapsed = now - f->previous_ms;
    if (!f->initialized || elapsed >= IMU_STALE_MS) {
        rolling_init(&f->stats, f->vertical_bins, MOTION_WINDOW);
        f->initialized = true;
        f->valid = false;
        f->bin_ms = now - MOTION_BIN_MS;
        f->jerk = 0.0f;
        f->peak = 0.0f;
        step->primed = false;
        step->rising = false;
    } else if (elapsed) {
        f->jerk = fabsf(o->magnitude - f->previous_g) * 1000.0f / (float)elapsed;
    }
    Vec3 a = imu->accel, g = o->gravity;
    f->vertical = a.x * g.x + a.y * g.y + a.z * g.z - 1.0f;
    (void)step_update(step, now, f->vertical);
    f->previous_g = o->magnitude;
    f->previous_ms = now;
    if (o->magnitude > f->peak) f->peak = o->magnitude;
    if (now - f->bin_ms >= MOTION_BIN_MS) {
        f->bins[f->stats.head] = (MotionBin){f->peak, o->pitch, a.x - g.x};
        rolling_push(&f->stats, f->vertical);
        f->peak = 0.0f;
        f->bin_ms = now;
    }
}

void features_summarize(MotionFeatures *f)
{
    size_t count = f->stats.count;
    f->valid = count >= MOTION_WINDOW / 4u;
    if (count == 0u) return;
    f->variance = rolling_variance(&f->stats);
    f->rms = rolling_rms(&f->stats);
    float min = f->bins[0].pitch, max = min, forward = 0.0f;
    for (size_t i = 0; i < count; ++i) {
        float p = f->bins[i].pitch;
        if (p < min) min = p;
        if (p > max) max = p;
        forward += f->bins[i].forward;
    }
    f->pitch_range = max - min;
    f->forward_mean = forward / (float)count;
}
