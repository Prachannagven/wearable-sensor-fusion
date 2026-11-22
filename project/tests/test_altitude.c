#include "algorithms/altitude.h"
#include "sensor-drivers/bmp280.h"
#include <assert.h>
#include <math.h>
#include <string.h>

static BusStatus fixture_read(void *context, uint8_t device, uint8_t reg, uint8_t *p, size_t n)
{
    (void)context;
    (void)device;
    static const uint16_t calib[] = {27504u,26435u,(uint16_t)-1000,36477u,
        (uint16_t)-10685,3024u,2855u,140u,(uint16_t)-7,15500u,(uint16_t)-14600,6000u};
    if (reg == 0xD0u && n == 1u) *p = 0x58u;
    else if (reg == 0xF3u && n == 1u) *p = 0u;
    else if (reg == 0x88u && n == 24u) {
        for (size_t i = 0; i < 12u; ++i) {
            p[2u * i] = (uint8_t)calib[i];
            p[2u * i + 1u] = (uint8_t)(calib[i] >> 8);
        }
    } else if (reg == 0xF7u && n == 6u) {
        const uint8_t data[] = {0x65u,0x5Au,0xC0u,0x7Eu,0xEDu,0x00u};
        memcpy(p, data, n);
    } else return BUS_ERROR;
    return BUS_OK;
}

static BusStatus fixture_write(void *context, uint8_t device, uint8_t reg, const uint8_t *p, size_t n)
{
    (void)context; (void)device; (void)reg; (void)p; (void)n;
    return BUS_OK;
}

int main(void)
{
    assert(altitude_relative(101325.0f, 101325.0f) == 0.0f);
    assert(altitude_relative(101300.0f, 101325.0f) > 2.0f);
    assert(altitude_relative(101350.0f, 101325.0f) < -2.0f);

    Altitude a = {0};
    for (uint32_t i = 0; i <= ALT_WINDOW; ++i) {
        BaroSample input = {{i * ALT_BIN_MS, true}, 101325.0f - 5.0f * i, 20.0f};
        altitude_update(&a, &input, i);
    }
    assert(a.trend_valid && a.delta > 0.0f && a.per_step > 0.0f);
    BaroSample after_gap = {{10000u, true}, 101325.0f, 20.0f};
    altitude_update(&a, &after_gap, 8u);
    assert(!a.trend_valid);

    Bmp280 bmp = {.io = {NULL, fixture_read, fixture_write}};
    BaroSample sample;
    assert(bmp280_init(&bmp, 1u, 3u, 2u) == BUS_OK);
    assert(bmp280_sample(&bmp, 10u, &sample) == BUS_OK);
    assert(sample.time.valid && sample.time.ms == 10u);
    assert(fabsf(sample.temperature_c - 25.08f) < 0.02f);
    assert(fabsf(sample.pressure_pa - 100653.3f) < 1.0f);
    return 0;
}
