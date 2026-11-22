#include "algorithms/fall_fsm.h"
#include <math.h>

static float angle_delta(float a, float b)
{
    float delta = fabsf(a - b);
    return delta > 180.0f ? 360.0f - delta : delta;
}

void fall_update(FallFsm *f, uint32_t now, bool valid, float acceleration, float jerk,
                 float gyro, float pitch, float roll)
{
    if (f->state == EMERGENCY_CONFIRMED_FALL) return;
    if (f->state == EMERGENCY_POSSIBLE_FALL && now - f->event_ms >= FALL_TIMEOUT_MS) {
        f->state = EMERGENCY_NORMAL;
        ++f->rejected;
        return;
    }
    if (!valid) {
        f->quiet = f->active = false;
        return;
    }
    bool impact = acceleration >= FALL_IMPACT_G;
    if (f->state == EMERGENCY_NORMAL) {
        if (impact || jerk >= FALL_JERK_GPS || gyro >= FALL_ROTATION_DPS) {
            const FallHistoryPoint *previous = &f->history[
                (f->history_head + FALL_HISTORY - f->history_count) % FALL_HISTORY];
            bool fresh = f->history_count && now - previous->ms < FALL_HISTORY * 20u;
            f->pitch_before = fresh ? previous->pitch : pitch;
            f->roll_before = fresh ? previous->roll : roll;
            f->event_ms = now;
            f->impact = impact;
            f->posture = f->quiet = f->active = f->acknowledged = false;
            f->state = EMERGENCY_POSSIBLE_FALL;
            ++f->suspected;
        } else {
            f->history[f->history_head] = (FallHistoryPoint){now, acceleration, pitch, roll};
            f->history_head = (uint8_t)((f->history_head + 1u) % FALL_HISTORY);
            if (f->history_count < FALL_HISTORY) ++f->history_count;
        }
        return;
    }

    f->impact |= impact;
    f->posture = angle_delta(f->pitch_before, pitch) >= FALL_POSTURE_DEG ||
                 angle_delta(f->roll_before, roll) >= FALL_POSTURE_DEG;
    bool quiet = fabsf(acceleration - 1.0f) <= FALL_QUIET_G && gyro <= FALL_QUIET_DPS;
    if (quiet) {
        if (!f->quiet) f->quiet_since = now;
        if (f->impact && f->posture && now - f->quiet_since >= FALL_QUIET_MS) {
            f->state = EMERGENCY_CONFIRMED_FALL;
            ++f->confirmed;
        }
    } else if (!f->posture && !impact) {
        if (!f->active) f->active_since = now;
        if (now - f->active_since >= FALL_RECOVERY_MS) {
            f->state = EMERGENCY_NORMAL;
            ++f->rejected;
        }
    }
    f->active = !quiet && !f->posture && !impact;
    f->quiet = quiet;
}

void fall_acknowledge(FallFsm *f)
{
    if (f->state == EMERGENCY_CONFIRMED_FALL) {
        f->state = EMERGENCY_NORMAL;
        f->acknowledged = true;
        f->history_count = 0u;
    }
}
