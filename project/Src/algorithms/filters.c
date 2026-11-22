#include "algorithms/filters.h"
#include <math.h>

void rolling_init(RollingStats *s, float *storage, size_t capacity)
{
    *s = (RollingStats){.samples = storage, .capacity = capacity};
}

void rolling_push(RollingStats *s, float value)
{
    if (!s->capacity) return;
    if (s->count == s->capacity) {
        float old = s->samples[s->head];
        s->sum -= old;
        s->squares -= old * old;
    } else {
        ++s->count;
    }
    s->samples[s->head] = value;
    if (++s->head == s->capacity) s->head = 0;
    s->sum += value;
    s->squares += value * value;
}

float rolling_mean(const RollingStats *s)
{
    return s->count ? s->sum / (float)s->count : 0.0f;
}

float rolling_variance(const RollingStats *s)
{
    if (!s->count) return 0.0f;
    float mean = rolling_mean(s);
    float variance = s->squares / (float)s->count - mean * mean;
    return variance > 0.0f ? variance : 0.0f;
}

float rolling_rms(const RollingStats *s)
{
    return s->count && s->squares > 0.0f ? sqrtf(s->squares / (float)s->count) : 0.0f;
}

float filter_iir(float previous, float sample, float alpha)
{
    return previous + alpha * (sample - previous);
}

float filter_median3(float a, float b, float c)
{
    if (a > b) { float tmp = a; a = b; b = tmp; }
    return c < a ? a : c > b ? b : c;
}
