#include "periph-drivers/i2c.h"
#include "periph-drivers/timer.h"

#define I2C_TIMEOUT_US 5000u
#define I2C_POLL_LIMIT 100000u
#define I2C_ERRORS (I2C_SR1_AF | I2C_SR1_ARLO | I2C_SR1_BERR | I2C_SR1_OVR)

static BusStatus wait_sr1(I2C_TypeDef *i2c, uint32_t flags, uint32_t deadline)
{
    for (unsigned i = 0; i < I2C_POLL_LIMIT; ++i) {
        uint32_t status = i2c->SR1;
        if (status & I2C_SR1_ARLO) return BUS_ARBITRATION;
        if (status & I2C_SR1_BERR) return BUS_ERROR;
        if (status & I2C_SR1_OVR) return BUS_OVERRUN;
        if (status & I2C_SR1_AF) return BUS_NACK;
        if (status & flags) return BUS_OK;
        if (time_due(timer_us(), deadline)) break;
    }
    return BUS_TIMEOUT;
}

static bool idle(I2C_TypeDef *i2c, uint32_t deadline)
{
    for (unsigned i = 0; i < I2C_POLL_LIMIT; ++i) {
        if (!(i2c->SR2 & I2C_SR2_BUSY) && !(i2c->CR1 & I2C_CR1_STOP)) return true;
        if (time_due(timer_us(), deadline)) break;
    }
    return false;
}

static bool line(GpioPin pin, bool high)
{
    gpio_write(pin, high);
    uint32_t start = timer_us();
    for (unsigned i = 0; i < I2C_POLL_LIMIT; ++i) {
        uint32_t elapsed = timer_us() - start;
        if (elapsed >= 5u && gpio_read(pin) == high) return true;
        if (elapsed >= 100u) break;
    }
    return false;
}

BusStatus i2c_recover(I2cBus *bus)
{
    I2C_TypeDef *i2c = bus->regs;
    i2c->CR1 = 0u;
    gpio_write(bus->scl, true);
    gpio_write(bus->sda, true);
    gpio_config(bus->scl, GPIO_OPEN_DRAIN, GPIO_2MHZ, false);
    gpio_config(bus->sda, GPIO_OPEN_DRAIN, GPIO_2MHZ, false);

    /* Single-master bus. Clock a stuck slave, then perform ES096's
       SDA-low, SCL-low, SCL-high, SDA-high sequence for the analog filter. */
    bool ok = line(bus->scl, true);
    for (unsigned pulse = 0; ok && !gpio_read(bus->sda) && pulse < 9u; ++pulse) {
        ok = line(bus->scl, false) && line(bus->scl, true);
    }
    ok = ok && gpio_read(bus->sda) && line(bus->sda, false) &&
         line(bus->scl, false) && line(bus->scl, true) && line(bus->sda, true);
    gpio_write(bus->scl, true);
    gpio_write(bus->sda, true);
    gpio_config(bus->scl, GPIO_AF_OPEN_DRAIN, GPIO_2MHZ, false);
    gpio_config(bus->sda, GPIO_AF_OPEN_DRAIN, GPIO_2MHZ, false);

    i2c->CR1 = I2C_CR1_SWRST;
    i2c->CR1 = 0u;
    i2c->CR2 = bus->peripheral_hz / 1000000u;
    i2c->CCR = (bus->peripheral_hz + 2u * bus->baud - 1u) / (2u * bus->baud);
    i2c->TRISE = i2c->CR2 + 1u;
    i2c->OAR1 = 1u << 14;
    i2c->CR1 = I2C_CR1_PE | I2C_CR1_ACK;
    return ok ? BUS_OK : BUS_STUCK;
}

BusStatus i2c_init(I2cBus *bus)
{
    if (bus->peripheral_hz < 2000000u || bus->peripheral_hz > 36000000u ||
        bus->peripheral_hz % 1000000u != 0u || bus->baud < 5000u || bus->baud > 100000u) {
        return BUS_INVALID;
    }
    return i2c_recover(bus);
}

static void clear_address(I2C_TypeDef *i2c)
{
    (void)i2c->SR1;
    (void)i2c->SR2;
}

static BusStatus address(I2C_TypeDef *i2c, uint8_t addr_byte, uint32_t deadline)
{
    i2c->CR1 |= I2C_CR1_START;
    BusStatus status = wait_sr1(i2c, I2C_SR1_SB, deadline);
    if (status != BUS_OK) return status;
    i2c->DR = addr_byte;
    return wait_sr1(i2c, I2C_SR1_ADDR, deadline);
}

static BusStatus begin(I2cBus *bus, uint8_t addr, uint8_t reg, uint32_t *deadline)
{
    I2C_TypeDef *i2c = bus->regs;
    if (!idle(i2c, timer_us() + I2C_TIMEOUT_US) && i2c_recover(bus) != BUS_OK) {
        return BUS_STUCK;
    }
    if (i2c->SR2 & I2C_SR2_BUSY) return BUS_STUCK;
    *deadline = timer_us() + I2C_TIMEOUT_US;
    i2c->SR1 = (uint16_t)~I2C_ERRORS;
    i2c->CR1 = I2C_CR1_PE | I2C_CR1_ACK;
    BusStatus status = address(i2c, (uint8_t)(addr << 1), *deadline);
    if (status != BUS_OK) return status;
    clear_address(i2c);
    i2c->DR = reg;
    return wait_sr1(i2c, I2C_SR1_BTF, *deadline);
}

static BusStatus finish(I2cBus *bus, BusStatus status)
{
    if (status == BUS_OK) return BUS_OK;
    ++bus->errors;
    I2C_TypeDef *i2c = bus->regs;
    if (status == BUS_STUCK) return status;
    if (status != BUS_ARBITRATION && (i2c->SR2 & I2C_SR2_MSL)) {
        i2c->CR1 |= I2C_CR1_STOP;
    }
    i2c->SR1 = (uint16_t)~I2C_ERRORS;
    if (status == BUS_TIMEOUT || status == BUS_ERROR || status == BUS_OVERRUN) {
        (void)idle(i2c, timer_us() + I2C_TIMEOUT_US);
        (void)i2c_recover(bus);
    }
    return status;
}

BusStatus i2c_write(I2cBus *bus, uint8_t addr, uint8_t reg, const uint8_t *data, size_t len)
{
    if (addr > 127u || !data || len == 0u) return BUS_INVALID;
    I2C_TypeDef *i2c = bus->regs;
    uint32_t deadline;
    BusStatus status = begin(bus, addr, reg, &deadline);
    for (size_t i = 0; status == BUS_OK && i < len; ++i) {
        i2c->DR = data[i];
        status = wait_sr1(i2c, I2C_SR1_BTF, deadline);
    }
    if (status == BUS_OK) i2c->CR1 |= I2C_CR1_STOP;
    return finish(bus, status);
}

static BusStatus receive(I2C_TypeDef *i2c, uint8_t *data, size_t len, uint32_t deadline)
{
    uint32_t irq = __get_PRIMASK();
    BusStatus status;
    if (len == 1u) {
        __disable_irq();
        i2c->CR1 &= ~I2C_CR1_ACK;
        clear_address(i2c);
        i2c->CR1 |= I2C_CR1_STOP;
        __set_PRIMASK(irq);
        status = wait_sr1(i2c, I2C_SR1_RXNE, deadline);
        if (status == BUS_OK) data[0] = (uint8_t)i2c->DR;
        return status;
    }
    if (len == 2u) {
        __disable_irq();
        clear_address(i2c);
        i2c->CR1 &= ~I2C_CR1_ACK;
        __set_PRIMASK(irq);
        status = wait_sr1(i2c, I2C_SR1_BTF, deadline);
        if (status != BUS_OK) return status;

        __disable_irq();
        i2c->CR1 |= I2C_CR1_STOP;
        data[0] = (uint8_t)i2c->DR;
        __set_PRIMASK(irq);
        data[1] = (uint8_t)i2c->DR;
        return BUS_OK;
    }

    clear_address(i2c);
    while (len > 3u) {
        status = wait_sr1(i2c, I2C_SR1_BTF, deadline);
        if (status != BUS_OK) return status;
        *data++ = (uint8_t)i2c->DR;
        --len;
    }
    status = wait_sr1(i2c, I2C_SR1_BTF, deadline);
    if (status != BUS_OK) return status;

    __disable_irq();
    i2c->CR1 &= ~I2C_CR1_ACK;
    data[0] = (uint8_t)i2c->DR;
    i2c->CR1 |= I2C_CR1_STOP;
    data[1] = (uint8_t)i2c->DR;
    __set_PRIMASK(irq);
    status = wait_sr1(i2c, I2C_SR1_RXNE, deadline);
    if (status == BUS_OK) data[2] = (uint8_t)i2c->DR;
    return status;
}

BusStatus i2c_read(I2cBus *bus, uint8_t addr, uint8_t reg, uint8_t *data, size_t len)
{
    if (addr > 127u || !data || len == 0u) return BUS_INVALID;
    I2C_TypeDef *i2c = bus->regs;
    uint32_t deadline;
    BusStatus status = begin(bus, addr, reg, &deadline);
    if (status == BUS_OK) {
        if (len == 2u) i2c->CR1 |= I2C_CR1_POS;
        status = address(i2c, (uint8_t)((addr << 1) | 1u), deadline);
    }
    if (status == BUS_OK) status = receive(i2c, data, len, deadline);
    return finish(bus, status);
}
