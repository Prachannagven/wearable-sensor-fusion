#include "bmp280.h"

I2C_Status_t BMP280_ReadRegister(
    BMP280_t *dev,
    uint8_t reg,
    uint8_t *value)
{
    return I2C1_ReadRegister(
        dev->address,
        reg,
        value
    );
}

I2C_Status_t BMP280_Init(BMP280_t *dev)
{
    I2C_Status_t status;
    uint8_t id = 0;

    dev->initialized = 0;
    dev->chip_id = 0;

    // Try address 0x76 first.
    dev->address = 0x76;

    status = BMP280_ReadRegister(
        dev, BMP280_REG_ID, &id
    );

    // Try address 0x77 if first attempt failed.
    if (status != I2C_OK || id != BMP280_CHIP_ID)
    {
        dev->address = 0x77;

        status = BMP280_ReadRegister(
            dev, BMP280_REG_ID, &id
        );
    }

    dev->chip_id = id;

    if (status != I2C_OK)
        return status;

    if (id != BMP280_CHIP_ID)
        return I2C_BUS_ERROR;

    dev->initialized = 1;

    return I2C_OK;
}
