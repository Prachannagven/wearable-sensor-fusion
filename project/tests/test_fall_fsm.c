#include "algorithms/fall_fsm.h"
#include <assert.h>

int main(void)
{
    FallFsm f = {0};
    fall_update(&f, 100u, true, 1.0f, 0.0f, 0.0f, 0.0f, 0.0f);
    fall_update(&f, 110u, true, 3.0f, 0.0f, 0.0f, 0.0f, 0.0f);
    assert(f.state == EMERGENCY_POSSIBLE_FALL && f.suspected == 1u);
    fall_acknowledge(&f);
    assert(f.state == EMERGENCY_POSSIBLE_FALL);
    for (uint32_t now = 120u; now <= 120u + FALL_QUIET_MS; now += 10u) {
        fall_update(&f, now, true, 1.0f, 0.0f, 0.0f, 50.0f, 0.0f);
    }
    assert(f.state == EMERGENCY_CONFIRMED_FALL && f.confirmed == 1u);
    fall_update(&f, 9000u, false, 0, 0, 0, 0, 0);
    assert(f.state == EMERGENCY_CONFIRMED_FALL);
    fall_acknowledge(&f);
    assert(f.state == EMERGENCY_NORMAL && f.acknowledged);

    fall_update(&f, 9100u, true, 2.0f, 40.0f, 0, 0, 0);
    assert(f.state == EMERGENCY_POSSIBLE_FALL);
    fall_update(&f, 9100u + FALL_TIMEOUT_MS, false, 0, 0, 0, 0, 0);
    assert(f.state == EMERGENCY_NORMAL && f.rejected == 1u);
    return 0;
}
