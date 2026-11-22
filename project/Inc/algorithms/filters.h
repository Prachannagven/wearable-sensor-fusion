#ifndef ALGO_FILTERS_H
#define ALGO_FILTERS_H
#include <stddef.h>
typedef struct {
    float *samples;
    size_t capacity, count, head;
    float sum, squares;
} RollingStats;
void rolling_init(RollingStats *s, float *storage, size_t capacity);
void rolling_push(RollingStats *s, float value);
float rolling_mean(const RollingStats *s);
float rolling_variance(const RollingStats *s);
float rolling_rms(const RollingStats *s);
float filter_iir(float previous, float sample, float alpha);
float filter_median3(float a, float b, float c);
#endif
