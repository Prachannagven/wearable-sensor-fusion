#ifndef PERIPH_SPI_H
#define PERIPH_SPI_H
#include "periph-drivers/bus_status.h"
#include "periph-drivers/gpio.h"
#include <stddef.h>
typedef struct {
    SPI_TypeDef *regs;
    GpioPin select;
    uint32_t control, errors;
} SpiBus;
BusStatus spi_init(SpiBus *bus, uint32_t clock_hz, uint32_t limit_hz, unsigned mode);
/* Keep CS asserted for the command byte and subsequent data bytes. */
BusStatus spi_command(SpiBus *bus, uint8_t command, const uint8_t *tx, uint8_t *rx, size_t len);
#endif
