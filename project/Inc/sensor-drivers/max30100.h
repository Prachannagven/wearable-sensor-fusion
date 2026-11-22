#ifndef SENSOR_MAX30100_H
#define SENSOR_MAX30100_H
#include "app_types.h"
#include "sensor-drivers/register_io.h"
typedef struct {
    RegisterIo io;
    uint8_t address;
    uint32_t lost;
} Max30100;
BusStatus max30100_id(const Max30100 *ppg, uint8_t *id);
BusStatus max30100_init(Max30100 *ppg, uint8_t red_current, uint8_t ir_current);
BusStatus max30100_pending(Max30100 *ppg, uint8_t *pending);
BusStatus max30100_sample(const Max30100 *ppg, uint32_t ms, PpgSample *sample);
#endif
