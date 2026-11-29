#include "signal-processing/feature_extraction.h"
#include "signal-processing/orientation.h"
#include "thresholds.h"
#include <math.h>

void Features_Push(FeatureWindow_t *w, const ImuFilterOutput_t *s) {
    if (!s->orientation.valid) {
        w->count = 0U;
        return;
    }
    const uint32_t elapsed = s->timestamp_ms - w->timestamp_ms;
    if (w->count != 0U && elapsed == 0U) return;
    if (elapsed > IMU_MAX_GAP_MS) w->count = 0U;
    w->timestamp_ms = s->timestamp_ms;
    const Vec3f_t g = Orientation_Gravity(s->orientation.attitude);
    const Vec3f_t d = {s->accel_g.x-g.x, s->accel_g.y-g.y, s->accel_g.z-g.z};
    w->vertical_g = g.x*d.x + g.y*d.y + g.z*d.z;
    w->forward_g = d.x;
    w->dynamics_g = sqrtf(d.x*d.x + d.y*d.y + d.z*d.z);
    const Vec3f_t gyro = s->gyro_dps;
    const float roll_norm = sqrtf(g.y*g.y + g.z*g.z);
    const float roll_scale = roll_norm > 1.0e-6f ? 1.0f/roll_norm : 0.0f;
    w->samples[w->head] = (MotionWindowSample_t){
        s->accel_magnitude_g, w->dynamics_g,
        sqrtf(gyro.x*gyro.x + gyro.y*gyro.y + gyro.z*gyro.z),
        s->orientation.pitch_deg, g.y*roll_scale, g.z*roll_scale, s->timestamp_ms
    };
    w->head = (w->head + 1U) % MOTION_WINDOW_CAPACITY;
    if (w->count < MOTION_WINDOW_CAPACITY) ++w->count;
    else if (s->timestamp_ms - w->samples[w->head].timestamp_ms < MOTION_WINDOW_MS) ++w->overruns;
}

bool Features_Evaluate(FeatureWindow_t *w, uint32_t now, MotionFeatures_t *out) {
    out->motion_valid = false;
    if (w->count == 0U || now - w->timestamp_ms > IMU_MAX_GAP_MS) return false;
    unsigned n = 0U;
    uint32_t age = 0U;
    float mean = 0, variance_sum = 0, acc2 = 0, gyro2 = 0, pitch = 0, roll_sin = 0, roll_cos = 0, peak = 0;
    for (unsigned i = 1U; i <= w->count; ++i) {
        const MotionWindowSample_t *s = &w->samples[(w->head + MOTION_WINDOW_CAPACITY - i) % MOTION_WINDOW_CAPACITY];
        age = now - s->timestamp_ms;
        if (age > MOTION_WINDOW_MS) { w->count = n; break; }
        ++n;
        const float diff = s->magnitude - mean;
        mean += diff/(float)n;
        variance_sum += diff*(s->magnitude - mean);
        acc2 += s->dynamic*s->dynamic;
        gyro2 += s->gyro*s->gyro;
        pitch += s->pitch;
        roll_sin += s->roll_y;
        roll_cos += s->roll_z;
        peak = fmaxf(peak, s->dynamic);
    }
    if (n < 20U || age < MOTION_WINDOW_MS / 2U) return false;
    out->timestamp_ms = w->timestamp_ms;
    out->accel_variance_g2 = variance_sum/(float)n;
    out->accel_rms_g = sqrtf(acc2/(float)n);
    out->gyro_rms_dps = sqrtf(gyro2/(float)n);
    out->pitch_mean_deg = pitch/(float)n;
    out->roll_mean_deg = atan2f(roll_sin, roll_cos) * 57.2957795f;
    out->impact_peak_g = peak;
    out->motion_valid = true;
    return true;
}
