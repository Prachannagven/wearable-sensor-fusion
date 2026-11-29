#include "classification/direction_estimation.h"
#include "app_config.h"
#include <assert.h>

int main(void) {
    DirectionEstimator_t d = {0};
    float score;
    assert(!Direction_GetScore(&d, 0U, &score));
    Direction_OnStep(&d, 0.1f, 500U);
    Direction_OnStep(&d, 0.1f, 1000U);
    Direction_OnStep(&d, 0.1f, 1500U);
#if APP_DIRECTION_POLARITY == 0
    assert(!Direction_GetScore(&d, 1500U, &score) && score == 0.0f);
#else
    assert(Direction_GetScore(&d, 1500U, &score) && score == (float)APP_DIRECTION_POLARITY);
#endif
    assert(!Direction_GetScore(&d, 4000U, &score));
}
