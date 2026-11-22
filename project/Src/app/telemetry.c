#include "app/telemetry.h"

typedef struct { char data[192]; size_t size; bool overflow; } Record;

static void character(Record *r, char c)
{
    if (r->size < sizeof r->data) r->data[r->size++] = c;
    else r->overflow = true;
}

static void whole(Record *r, uint32_t n)
{
    char buf[10];
    size_t i = 0u;
    do {
        buf[i++] = (char)('0' + n % 10u);
        n /= 10u;
    } while (n);
    while (i) character(r, buf[--i]);
}

static void fixed(Record *r, int32_t n, uint32_t scale)
{
    uint32_t magnitude = (uint32_t)n;
    if (n < 0) {
        character(r, '-');
        magnitude = 0u - magnitude;
    }
    whole(r, magnitude / scale);
    character(r, '.');
    while (scale > 1u) {
        magnitude %= scale;
        scale /= 10u;
        character(r, (char)('0' + magnitude / scale));
    }
}

static void number(Record *r, float f, bool valid)
{
    if (valid && f >= -1000000.0f && f <= 1000000.0f) {
        fixed(r, (int32_t)(f * 100.0f + (f < 0 ? -0.5f : 0.5f)), 100u);
    }
    character(r, ',');
}

static void field(Record *r, uint32_t value)
{
    whole(r, value);
    character(r, ',');
}

static bool send(Record *r, Telemetry t)
{
    character(r, '\r');
    character(r, '\n');
    return !r->overflow && t.send(t.context, r->data, r->size);
}

bool telemetry_header(Telemetry t)
{
    static const char header[] =
        "timestamp_ms,step_count,cadence_spm,pitch_deg,roll_deg,acceleration_g,jerk_gps,"
        "relative_altitude_m,heart_rate_bpm,heart_rate_valid,latitude,longitude,gps_valid,"
        "movement_state,direction,emergency_state,sensor_status\r\n";
    return t.send(t.context, header, sizeof header - 1u);
}

bool telemetry_state(Telemetry t, const SystemState *s)
{
    Record r = {0};
    field(&r, s->ms);
    field(&r, s->steps);
    number(&r, s->cadence, s->motion_valid);
    number(&r, s->pitch, s->motion_valid);
    number(&r, s->roll, s->motion_valid);
    number(&r, s->acceleration, s->motion_valid);
    number(&r, s->jerk, s->motion_valid);
    number(&r, s->altitude, s->altitude_valid);
    number(&r, s->bpm, s->heart_valid);
    field(&r, s->heart_valid);
    if (s->gps.time.valid) fixed(&r, s->gps.latitude_e7, 10000000u);
    character(&r, ',');
    if (s->gps.time.valid) fixed(&r, s->gps.longitude_e7, 10000000u);
    character(&r, ',');
    field(&r, s->gps.time.valid);
    field(&r, s->movement);
    field(&r, s->direction);
    field(&r, s->emergency);
    whole(&r, s->sensor_status);
    return send(&r, t);
}

bool telemetry_probe(Telemetry t, uint32_t now, const unsigned *values, size_t n)
{
    Record r = {0};
    whole(&r, now);
    for (size_t i = 0; i < n; ++i) {
        character(&r, ',');
        whole(&r, values[i]);
    }
    return send(&r, t);
}
