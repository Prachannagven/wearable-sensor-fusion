#ifndef BMP280_H
#define BMP280_H

#include "i2c.h"
#include <stdint.h>

#define BMP280_REG_ID  0xD0U
#define BMP280_CHIP_ID 0x58U

typedef struct {
    uint8_t address;
    uint8_t chip_id;
    uint8_t initialized;
} BMP280_t;

I2C_Status_t BMP280_Init(BMP280_t *dev);

I2C_Status_t BMP280_ReadRegister(
    BMP280_t *dev,
    uint8_t reg,
    uint8_t *value
);

#endif
