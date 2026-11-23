#ifndef MPU9250_REGISTERS_H
#define MPU9250_REGISTERS_H

#include "sensor-drivers/mpu9250.h"

/* Private SPI register interface shared with the AK8963 auxiliary driver. */
#define MPU9250_REG_USER_CTRL  0x6AU
#define MPU9250_I2C_MST_EN     0x20U
#define MPU9250_I2C_IF_DIS     0x10U

Sensor_Status_t MPU9250_WriteRegister(MPU9250_Handle_t *dev, uint8_t reg, uint8_t value);
Sensor_Status_t MPU9250_ReadRegisters(MPU9250_Handle_t *dev, uint8_t reg, uint8_t *data, uint16_t count);

#endif /* MPU9250_REGISTERS_H */
