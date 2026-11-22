#ifndef PERIPH_GPIO_H
#define PERIPH_GPIO_H
#include "board_config.h"
#include <stdbool.h>

typedef enum {
    GPIO_ANALOG = 0, GPIO_FLOATING = 4, GPIO_PULL = 8,
    GPIO_OUTPUT = 0, GPIO_OPEN_DRAIN = 4, GPIO_AF_OUTPUT = 8, GPIO_AF_OPEN_DRAIN = 12
} GpioMode;
typedef enum { GPIO_INPUT = 0, GPIO_10MHZ = 1, GPIO_2MHZ = 2, GPIO_50MHZ = 3 } GpioSpeed;
typedef struct { GPIO_TypeDef *port; uint8_t pin; } GpioPin;
void gpio_config(GpioPin pin, GpioMode mode, GpioSpeed speed, bool pull_up);
void gpio_write(GpioPin pin, bool high);
bool gpio_read(GpioPin pin);
void gpio_toggle(GpioPin pin);
void gpio_remap(uint32_t mask, uint32_t value);
void gpio_exti(GpioPin pin, unsigned port_code, bool rising, bool falling);
#endif
