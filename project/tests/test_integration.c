#include "app/scheduler.h"
#include "app/state_manager.h"
#include "app/telemetry.h"
#include "sensor-drivers/neo6m.h"
#include <assert.h>
#include <math.h>
#include <string.h>

static bool read_line(Neo6m *gps, uint32_t ms, const char *line)
{
    bool parsed = false;
    for (; *line; ++line) parsed |= neo6m_feed(gps, (uint8_t)*line, ms);
    return parsed;
}

static bool capture(void *context, const char *bytes, size_t n)
{
    char *out = context;
    assert(n < 256u);
    memcpy(out, bytes, n);
    out[n] = 0;
    return true;
}

int main(void)
{
    PeriodicTask task;
    scheduler_start(&task, UINT32_MAX - 5u, 10u);
    assert(!scheduler_due(&task, UINT32_MAX - 6u));
    assert(scheduler_due(&task, UINT32_MAX - 5u));
    assert(!scheduler_due(&task, 3u));
    assert(scheduler_due(&task, 24u) && task.missed == 2u);

    Neo6m gps = {0};
    assert(read_line(&gps, 20u, "$GPRMC,123519,A,4807.038,N,01131.000,E,022.4,084.4,230394,003.1,W*6A\r\n"));
    assert(gps.fix.time.valid && gps.fix.speed_valid);
    assert(gps.fix.latitude_e7 == 481173000 && gps.fix.longitude_e7 == 115166667);
    assert(gps.fix.speed_mm_s == 11524 && gps.fix.utc_ms == 45319000u);
    assert(!read_line(&gps, 21u, "$GPRMC,123519,A,4807.038,N,01131.000,E,022.4,084.4,230394,003.1,W*00\r\n"));
    neo6m_expire(&gps, 3020u, GPS_STALE_MS);
    assert(!gps.fix.time.valid && !gps.fix.speed_valid);

    StateManager state = {0};
    for (uint32_t ms = 0u; ms <= CALIBRATION_MS + 1200u; ms += 10u) {
        ImuSample imu = {{ms, true}, {0.0f,0.0f,1.0f}, {0.0f,0.0f,0.0f}};
        state_imu(&state, &imu);
        state_update(&state, &gps.fix, false, ms, ms % 200u == 0u);
    }
    assert(state.calibrated && state.state.motion_valid);
    state_update(&state, &gps.fix, false, CALIBRATION_MS + 1300u, true);
    assert(!state.state.motion_valid && state.state.movement == MOVEMENT_UNKNOWN);

    HeartRate heart = {0};
    for (uint32_t ms = 0; ms < 6000u; ms += 10u) {
        float signal = 20000.0f + 700.0f * sinf(6.2831853f * (float)ms / 800.0f);
        PpgSample p = {{ms, true}, 15000u, (uint16_t)signal};
        heart_update(&heart, &p);
    }
    assert(heart.valid && fabsf(heart.bpm - 75.0f) < 1.0f);
    heart_expire(&heart, 6300u);
    assert(!heart.valid);

    char output[256];
    Telemetry t = {output, capture};
    assert(telemetry_header(t) && strstr(output, "heart_rate_valid,latitude"));
    assert(telemetry_state(t, &state.state) && strstr(output, ",,,,,,,,0,,,0,"));
    return 0;
}
