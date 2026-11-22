#include "periph-drivers/gpio.h"

void gpio_config(GpioPin pin, GpioMode mode, GpioSpeed speed, bool pull_up)
{
    if (mode == GPIO_PULL && speed == GPIO_INPUT) gpio_write(pin, pull_up);
    volatile uint32_t *config = pin.pin < 8u ? &pin.port->CRL : &pin.port->CRH;
    unsigned shift = (pin.pin & 7u) * 4u;
    *config = (*config & ~(15u << shift)) | ((mode | speed) << shift);
}

void gpio_write(GpioPin pin, bool high)
{
    pin.port->BSRR = 1u << (pin.pin + (high ? 0u : 16u));
}

bool gpio_read(GpioPin pin)
{
    return (pin.port->IDR & (1u << pin.pin)) != 0u;
}

void gpio_toggle(GpioPin pin)
{
    gpio_write(pin, (pin.port->ODR & (1u << pin.pin)) == 0u);
}

void gpio_remap(uint32_t mask, uint32_t value)
{
    /* MAPR.SWJ_CFG readback is undefined. Initially keep SWD and JTAG enabled. */
    static uint32_t swj;
    const uint32_t swj_mask = 7u << 24;
    swj = (swj & ~mask) | (value & mask & swj_mask);
    AFIO->MAPR = (AFIO->MAPR & ~(mask | swj_mask)) | (value & mask) | swj;
}

void gpio_exti(GpioPin pin, unsigned port_code, bool rising, bool falling)
{
    unsigned shift = (pin.pin & 3u) * 4u;
    unsigned slot = pin.pin / 4u;
    uint32_t bit = 1u << pin.pin;
    EXTI->IMR &= ~bit;
    AFIO->EXTICR[slot] = (AFIO->EXTICR[slot] & ~(15u << shift)) | ((port_code & 15u) << shift);
    EXTI->RTSR = (EXTI->RTSR & ~bit) | (rising ? bit : 0u);
    EXTI->FTSR = (EXTI->FTSR & ~bit) | (falling ? bit : 0u);
    EXTI->PR = bit;
    if (rising || falling) EXTI->IMR |= bit;
}
