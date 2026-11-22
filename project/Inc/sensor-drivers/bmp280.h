#ifndef SENSOR_BMP280_H
#define SENSOR_BMP280_H
#include "app_types.h"
#include "sensor-drivers/register_io.h"
typedef struct {
    RegisterIo io;
    uint16_t t1, p1;
    int16_t t2, t3, p2, p3, p4, p5, p6, p7, p8, p9;
} Bmp280;
BusStatus bmp280_id(const Bmp280 *bmp, uint8_t *id);
BusStatus bmp280_init(Bmp280 *bmp, unsigned temp_os, unsigned pressure_os, unsigned filter);
BusStatus bmp280_sample(const Bmp280 *bmp, uint32_t now, BaroSample *sample);
#endif
