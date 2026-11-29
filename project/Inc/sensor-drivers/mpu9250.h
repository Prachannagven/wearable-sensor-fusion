#ifndef MPU9250_H
#define MPU9250_H

#ifdef __cplusplus
extern "C" {
#endif

#include "app_types.h"
#include "periph-drivers/spi.h"

#define MPU9250_WHO_AM_I  0x71U
#define MPU9255_WHO_AM_I  0x73U

typedef enum {
    MPU_ACCEL_2G  = 0x00,
    MPU_ACCEL_4G  = 0x01,
    MPU_ACCEL_8G  = 0x02,
    MPU_ACCEL_16G = 0x03
} MPU_AccelRange_t;

typedef enum {
    MPU_GYRO_250DPS  = 0x00,
    MPU_GYRO_500DPS  = 0x01,
    MPU_GYRO_1000DPS = 0x02,
    MPU_GYRO_2000DPS = 0x03
} MPU_GyroRange_t;

typedef enum {
    MPU_DLPF_250HZ = 0x00,
    MPU_DLPF_184HZ = 0x01,
    MPU_DLPF_92HZ  = 0x02,
    MPU_DLPF_41HZ  = 0x03,
    MPU_DLPF_20HZ  = 0x04,
    MPU_DLPF_10HZ  = 0x05,
    MPU_DLPF_5HZ   = 0x06
} MPU_DLPF_t;

typedef enum {
    MPU_PWR_NORMAL = 0,
    MPU_PWR_SLEEP  = 1,
    MPU_PWR_CYCLE  = 2
} MPU_PowerMode_t;

typedef struct {
    MPU_AccelRange_t accel_range;
    MPU_GyroRange_t  gyro_range;
    MPU_DLPF_t       dlpf_cfg;
    uint8_t          sample_rate_div;
    bool             enable_drdy_int;
} MPU9250_Config_t;

typedef struct {
    Vec3f_t gyro_bias_dps;
    Vec3f_t accel_bias_g;
    Vec3f_t accel_scale;
    Vec3f_t g_ref;
    bool    is_calibrated;
} MPU9250_Calib_t;

typedef struct {
    Vec3i16_t accel;
    Vec3i16_t gyro;
    int16_t   temp;
} MPU9250_RawData_t;

typedef struct {
    SPI_Bus_t        *bus;
    GPIO_TypeDef     *cs_port;
    uint16_t          cs_pin;
    MPU9250_Config_t  config;
    MPU9250_Calib_t   calib;
    MPU9250_RawData_t raw;
    IMU_Data_t    data;
    float             accel_lsb_per_g;
    float             gyro_lsb_per_dps;
    volatile bool     data_ready;
    volatile bool     int_flag;
} MPU9250_Handle_t;

Sensor_Status_t MPU_Init(MPU9250_Handle_t *dev, SPI_Bus_t *bus, GPIO_TypeDef *cs_port,
                        uint16_t cs_pin, const MPU9250_Config_t *cfg);
Sensor_Status_t MPU_Reset(MPU9250_Handle_t *dev);
Sensor_Status_t MPU_WhoAmI(MPU9250_Handle_t *dev, uint8_t *who_am_i);
Sensor_Status_t MPU_SetAccelRange(MPU9250_Handle_t *dev, MPU_AccelRange_t range);
Sensor_Status_t MPU_SetGyroRange(MPU9250_Handle_t *dev, MPU_GyroRange_t range);
Sensor_Status_t MPU_SetDLPF(MPU9250_Handle_t *dev, MPU_DLPF_t dlpf);
Sensor_Status_t MPU_SetSampleRate(MPU9250_Handle_t *dev, uint8_t div);
Sensor_Status_t MPU_EnableDataReadyINT(MPU9250_Handle_t *dev, bool enable);
Sensor_Status_t MPU_SetPowerMode(MPU9250_Handle_t *dev, MPU_PowerMode_t mode);

Sensor_Status_t MPU_CalibrateGyroStatic(MPU9250_Handle_t *dev, uint16_t num_samples);
Sensor_Status_t MPU_RecordUprightReference(MPU9250_Handle_t *dev, uint16_t num_samples);
void            MPU_SetManualOffsets(MPU9250_Handle_t *dev, Vec3f_t gyro_bias_dps, Vec3f_t accel_bias_g);
Sensor_Status_t MPU_SelfTest(MPU9250_Handle_t *dev, float *accel_dev_pct, float *gyro_dev_pct);

/* Polling reads and clears the device data-ready status. */
Sensor_Status_t MPU_DataReady(MPU9250_Handle_t *dev, bool *ready);
Sensor_Status_t MPU_ReadRaw_Blocking(MPU9250_Handle_t *dev);
/* Restore scale registers if they changed and return NOT_READY to discard the current sample. */
Sensor_Status_t MPU_CheckRanges(MPU9250_Handle_t *dev);
void            MPU_EXTI_Callback(MPU9250_Handle_t *dev);

void            MPU_ParseRawToSI(MPU9250_Handle_t *dev, uint32_t timestamp_ms);
float           MPU_GetAccelMagnitude(const IMU_Data_t *data);
float           MPU_GetTempC(const MPU9250_Handle_t *dev);


#ifdef __cplusplus
}
#endif

#endif /* MPU9250_H */
