#ifndef I2C_H
#define I2C_H

#include "stm32f4xx.h"
#include <stdint.h>

typedef enum {
    I2C_OK = 0,
    I2C_TIMEOUT,
    I2C_NACK,
    I2C_BUS_ERROR
} I2C_Status_t;

// pclk1_hz = actual APB1 peripheral clock
void I2C1_Init(uint32_t pclk1_hz);

// Read one register from a 7-bit I2C device
I2C_Status_t I2C1_ReadRegister(
    uint8_t device_addr,
    uint8_t reg_addr,
    uint8_t *data
);

#endif