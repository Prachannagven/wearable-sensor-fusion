#ifndef PERIPH_I2C_H
#define PERIPH_I2C_H
#include "periph-drivers/bus_status.h"
#include "periph-drivers/gpio.h"
#include <stddef.h>

typedef struct {
    I2C_TypeDef *regs;
    GpioPin scl, sda;
    uint32_t peripheral_hz, baud;
    uint32_t errors;
} I2cBus;
BusStatus i2c_init(I2cBus *bus);
BusStatus i2c_recover(I2cBus *bus);
BusStatus i2c_read(I2cBus *bus, uint8_t address, uint8_t reg, uint8_t *data, size_t length);
BusStatus i2c_write(I2cBus *bus, uint8_t address, uint8_t reg, const uint8_t *data, size_t length);
#endif
