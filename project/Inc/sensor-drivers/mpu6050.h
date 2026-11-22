#ifndef SENSOR_MPU6050_H
#define SENSOR_MPU6050_H
#include "app_types.h"
#include "sensor-drivers/register_io.h"

typedef struct {
    RegisterIo io;
    uint8_t address;
    float accel_scale, gyro_scale;
    Vec3 gyro_bias;
} Mpu6050;
BusStatus mpu6050_id(const Mpu6050 *mpu, uint8_t *id);
BusStatus mpu6050_init(Mpu6050 *mpu, unsigned accel_range, unsigned gyro_range,
                       uint8_t dlpf, uint8_t divider);
BusStatus mpu6050_sample(const Mpu6050 *mpu, uint32_t now, ImuSample *sample);
#endif
