#include "sensor-drivers/neo6m.h"
#include <stddef.h>
#include <string.h>

static int hex(char c)
{
    if (c >= '0' && c <= '9') return c - '0';
    if (c >= 'A' && c <= 'F') return c - 'A' + 10;
    if (c >= 'a' && c <= 'f') return c - 'a' + 10;
    return -1;
}

static bool digit(char c)
{
    return c >= '0' && c <= '9';
}

/* Parse a field to the requested fixed-point precision, checking every digit. */
static bool decimal(const char *s, uint32_t scale, uint32_t *out)
{
    if (!digit(*s)) return false;
    uint32_t n = 0u;
    while (digit(*s)) {
        if (n >= 100000u) return false;
        n = n * 10u + (unsigned)(*s++ - '0');
    }
    if (n > UINT32_MAX / scale) return false;
    n *= scale;
    if (*s == '.') {
        ++s;
        if (!digit(*s)) return false;
        while (digit(*s)) {
            scale /= 10u;
            unsigned amount = (unsigned)(*s++ - '0') * scale;
            if (UINT32_MAX - n < amount) return false;
            n += amount;
        }
    }
    if (*s) return false;
    *out = n;
    return true;
}

static bool utc(const char *s, uint32_t *out)
{
    if (strcspn(s, ".") != 6u) return false;
    uint32_t value;
    if (!decimal(s, 1000u, &value)) return false;
    uint32_t h = value / 10000000u, m = value / 100000u % 100u, ms = value % 100000u;
    if (h >= 24u || m >= 60u || ms >= 61000u) return false;
    *out = (h * 60u + m) * 60000u + ms;
    return true;
}

static bool coordinate(const char *s, const char *hemisphere, bool latitude, int32_t *out)
{
    unsigned degree_digits = latitude ? 2u : 3u;
    if (strcspn(s, ".") != degree_digits + 2u || !hemisphere[0] || hemisphere[1]) return false;
    unsigned degree = 0u;
    for (unsigned i = 0; i < degree_digits; ++i) {
        if (!digit(s[i])) return false;
        degree = degree * 10u + (unsigned)(s[i] - '0');
    }
    uint32_t minutes;
    if (!decimal(s + degree_digits, 1000000u, &minutes) || minutes >= 60000000u) return false;
    unsigned max = latitude ? 90u : 180u;
    if (degree > max || (degree == max && minutes)) return false;
    int32_t e7 = (int32_t)(degree * 10000000u + (minutes + 3u) / 6u);
    if (*hemisphere == (latitude ? 'S' : 'W')) e7 = -e7;
    else if (*hemisphere != (latitude ? 'N' : 'E')) return false;
    *out = e7;
    return true;
}

static bool parse(Neo6m *gps, uint32_t now)
{
    char *s = gps->sentence;
    char *star = strchr(s, '*');
    if (!star || strlen(star) != 3u) return false;
    int hi = hex(star[1]), lo = hex(star[2]);
    if (hi < 0 || lo < 0) return false;
    uint8_t sum = 0u;
    for (const char *p = s; p != star; ++p) sum ^= (uint8_t)*p;
    if (sum != (uint8_t)((hi << 4) | lo)) return false;
    *star = 0;
    char *field[10] = {s};
    size_t count = 1u;
    for (char *p = s; *p && count < sizeof field / sizeof field[0]; ++p) {
        if (*p == ',') {
            *p = 0;
            field[count++] = p + 1;
        }
    }
    if (count < 8u || strlen(field[0]) != 5u) return false;
    bool rmc = strcmp(field[0] + 2, "RMC") == 0;
    if (!rmc && strcmp(field[0] + 2, "GGA") != 0) return false;

    GpsFix fix = gps->fix;
    if (!utc(field[1], &fix.utc_ms)) return false;
    uint32_t quality = 0u;
    if (!rmc && !decimal(field[6], 1u, &quality)) return false;
    bool active = rmc ? strcmp(field[2], "A") == 0 : quality != 0u;
    fix.time = (SampleTime){now, active};
    unsigned i = rmc ? 3u : 2u;
    if (active && (!coordinate(field[i], field[i + 1], true, &fix.latitude_e7) ||
                   !coordinate(field[i + 2], field[i + 3], false, &fix.longitude_e7))) return false;
    if (rmc || !active) {
        uint32_t knots_milli = 0u;
        fix.speed_valid = active && decimal(field[7], 1000u, &knots_milli) && knots_milli <= 2000000u;
        if (fix.speed_valid) {
            fix.speed_mm_s = (knots_milli * 463u + 450u) / 900u;
            gps->speed_ms = now;
        }
    }
    gps->fix = fix;
    ++gps->good_sentences;
    return true;
}

bool neo6m_feed(Neo6m *gps, uint8_t byte, uint32_t now)
{
    if (byte == '$') {
        gps->length = 0u;
        gps->collecting = true;
    } else if (gps->collecting) {
        if (byte == '\n' || byte == '\r') {
            gps->collecting = false;
            gps->sentence[gps->length] = 0;
            if (parse(gps, now)) return true;
            ++gps->rejected;
        } else if (gps->length < sizeof gps->sentence - 1u && byte >= 32u && byte <= 126u) {
            gps->sentence[gps->length++] = (char)byte;
        } else {
            gps->collecting = false;
            ++gps->rejected;
        }
    }
    return false;
}

void neo6m_expire(Neo6m *gps, uint32_t now, uint32_t maximum_age)
{
    if (now - gps->fix.time.ms >= maximum_age) gps->fix.time.valid = false;
    if (!gps->fix.time.valid || now - gps->speed_ms >= maximum_age) gps->fix.speed_valid = false;
}
