#ifndef SENSOR_SSD1306_H
#define SENSOR_SSD1306_H
#include "sensor-drivers/register_io.h"
#include <stdbool.h>

typedef struct {
    RegisterIo io;
    uint8_t address, page, column;
    char lines[4][22];
    bool refreshing;
    bool sh1106;
} Ssd1306;
BusStatus ssd1306_init(Ssd1306 *display);
void ssd1306_clear(Ssd1306 *display);
void ssd1306_text(Ssd1306 *display, unsigned row, unsigned col, const char *text);
void ssd1306_uint(Ssd1306 *display, unsigned row, unsigned col, uint32_t value);
void ssd1306_refresh(Ssd1306 *display);
/* Send at most 16 display-data bytes per call. */
BusStatus ssd1306_service(Ssd1306 *display);
#endif
