#include "periph-drivers/spi.h"
#include "periph-drivers/timer.h"

#define SPI_TIMEOUT_US 2000u
#define SPI_POLL_LIMIT 100000u

BusStatus spi_init(SpiBus *bus, uint32_t clock_hz, uint32_t limit_hz, unsigned mode)
{
    if (clock_hz == 0u || limit_hz == 0u || mode > 3u) return BUS_INVALID;
    unsigned br = 0u;
    while ((clock_hz >> (br + 1u)) > limit_hz && br < 7u) ++br;
    if ((clock_hz >> (br + 1u)) > limit_hz) return BUS_INVALID;
    bus->control = SPI_CR1_SSM | SPI_CR1_SSI | SPI_CR1_MSTR | SPI_CR1_SPE |
                   (br << 3) | mode;
    gpio_write(bus->select, true);
    gpio_config(bus->select, GPIO_OUTPUT, GPIO_2MHZ, false);
    bus->regs->CR1 = 0u;
    bus->regs->CR2 = 0u;
    bus->regs->CR1 = bus->control;
    return BUS_OK;
}

static BusStatus wait_flag(SPI_TypeDef *spi, uint32_t flag, uint32_t expected, uint32_t deadline)
{
    for (unsigned i = 0; i < SPI_POLL_LIMIT; ++i) {
        uint32_t status = spi->SR;
        if (status & SPI_SR_OVR) return BUS_OVERRUN;
        if (status & SPI_SR_MODF) return BUS_ERROR;
        if ((status & flag) == expected) return BUS_OK;
        if (time_due(timer_us(), deadline)) break;
    }
    return BUS_TIMEOUT;
}

static BusStatus exchange(SPI_TypeDef *spi, uint8_t tx, uint8_t *rx, uint32_t deadline)
{
    BusStatus status = wait_flag(spi, SPI_SR_TXE, SPI_SR_TXE, deadline);
    if (status == BUS_OK) {
        spi->DR = tx;
        status = wait_flag(spi, SPI_SR_RXNE, SPI_SR_RXNE, deadline);
        if (status == BUS_OK) *rx = (uint8_t)spi->DR;
    }
    return status;
}

BusStatus spi_command(SpiBus *bus, uint8_t cmd, const uint8_t *tx, uint8_t *rx, size_t len)
{
    if (len > 0u && !tx && !rx) return BUS_INVALID;
    SPI_TypeDef *spi = bus->regs;
    uint32_t deadline = timer_us() + SPI_TIMEOUT_US;
    uint8_t byte;
    gpio_write(bus->select, false);
    BusStatus status = exchange(spi, cmd, &byte, deadline);
    for (size_t i = 0; i < len && status == BUS_OK; ++i) {
        status = exchange(spi, tx ? tx[i] : 0u, &byte, deadline);
        if (rx && status == BUS_OK) rx[i] = byte;
    }
    if (status == BUS_OK) status = wait_flag(spi, SPI_SR_TXE, SPI_SR_TXE, deadline);
    if (status == BUS_OK) status = wait_flag(spi, SPI_SR_BSY, 0u, deadline);
    if (status != BUS_OK) {
        ++bus->errors;
        spi->CR1 = 0u;
        (void)spi->DR;
        (void)spi->SR;
    }
    gpio_write(bus->select, true);
    if (status != BUS_OK) spi->CR1 = bus->control;
    return status;
}
