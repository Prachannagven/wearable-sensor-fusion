#ifndef SENSOR_REGISTER_IO_H
#define SENSOR_REGISTER_IO_H
#include "periph-drivers/bus_status.h"
#include <stddef.h>
#include <stdint.h>

typedef struct {
    void *context;
    BusStatus (*read)(void *context, uint8_t device, uint8_t reg, uint8_t *data, size_t len);
    BusStatus (*write)(void *context, uint8_t device, uint8_t reg, const uint8_t *data, size_t len);
} RegisterIo;

static inline BusStatus register_write(RegisterIo io, uint8_t device, uint8_t reg, uint8_t value)
{
    return io.write(io.context, device, reg, &value, 1u);
}
#endif
