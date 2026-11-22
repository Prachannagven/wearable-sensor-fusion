#include "algorithms/filters.h"
#include <assert.h>
#include <math.h>

int main(void)
{
    float buffer[3];
    RollingStats s;
    rolling_init(&s, buffer, 3u);
    assert(rolling_mean(&s) == 0.0f);
    for (int n = 1; n <= 5; ++n) rolling_push(&s, (float)n);
    assert(s.count == 3u && s.head == 2u);
    assert(rolling_mean(&s) == 4.0f);
    assert(fabsf(rolling_variance(&s) - 2.0f / 3.0f) < 0.0001f);
    assert(fabsf(rolling_rms(&s) - sqrtf(50.0f / 3.0f)) < 0.0001f);
    assert(filter_iir(12.0f, 16.0f, 0.25f) == 13.0f);
    assert(filter_median3(9.0f, 1.0f, 3.0f) == 3.0f);
    return 0;
}
