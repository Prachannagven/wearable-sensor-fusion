#ifndef MPU6050_H
#define MPU6050_H

#ifdef __cplusplus
extern "C" {
#endif

#include "app_types.h"
#include "periph-drivers/i2c.h"

#define MPU9265_I2C_ADDR_LOW    (0x68U << 1)
#define MPU9265_I2C_ADDR_HIGH   (0x69U << 1)
#define AK8963_I2C_ADDR         (0x0CU << 1)
#define MPU9265_DMA_BUF_LEN     14U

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
} MPU9265_Config_t;

typedef struct {
    Vec3f_t gyro_bias_dps;
    Vec3f_t accel_bias_g;
    Vec3f_t accel_scale;
    Vec3f_t g_ref;
    bool    is_calibrated;
} MPU9265_Calib_t;

typedef struct {
    Vec3i16_t accel;
    Vec3i16_t gyro;
    int16_t   temp;
    Vec3i16_t mag;
} MPU9265_RawData_t;

typedef struct {
    Vec3f_t  accel_g;
    Vec3f_t  gyro_dps;
    Vec3f_t  gyro_rads;
    Vec3f_t  mag_uT;
    float    temp_c;
    uint32_t timestamp_ms;
} MPU9265_Data_t;

typedef struct {
    I2C_Bus_t        *bus;
    uint16_t          dev_addr;
    MPU9265_Config_t  config;
    MPU9265_Calib_t   calib;
    MPU9265_RawData_t raw;
    MPU9265_Data_t    data;
    uint8_t           dma_buf[MPU9265_DMA_BUF_LEN];
    float             accel_lsb_per_g;
    float             gyro_lsb_per_dps;
    volatile bool     dma_busy;
    volatile bool     data_ready;
    volatile bool     int_flag;
} MPU9265_Handle_t;

Sensor_Status_t MPU_Init(MPU9265_Handle_t *dev, I2C_Bus_t *bus, uint16_t dev_addr, const MPU9265_Config_t *cfg);
Sensor_Status_t MPU_Reset(MPU9265_Handle_t *dev);
Sensor_Status_t MPU_WhoAmI(MPU9265_Handle_t *dev, uint8_t *who_am_i);
Sensor_Status_t MPU_SetAccelRange(MPU9265_Handle_t *dev, MPU_AccelRange_t range);
Sensor_Status_t MPU_SetGyroRange(MPU9265_Handle_t *dev, MPU_GyroRange_t range);
Sensor_Status_t MPU_SetDLPF(MPU9265_Handle_t *dev, MPU_DLPF_t dlpf);
Sensor_Status_t MPU_SetSampleRate(MPU9265_Handle_t *dev, uint8_t div);
Sensor_Status_t MPU_EnableDataReadyINT(MPU9265_Handle_t *dev, bool enable);
Sensor_Status_t MPU_SetPowerMode(MPU9265_Handle_t *dev, MPU_PowerMode_t mode);

Sensor_Status_t MPU_CalibrateGyroStatic(MPU9265_Handle_t *dev, uint16_t num_samples);
Sensor_Status_t MPU_RecordUprightReference(MPU9265_Handle_t *dev, uint16_t num_samples);
void            MPU_SetManualOffsets(MPU9265_Handle_t *dev, Vec3f_t gyro_bias_dps, Vec3f_t accel_bias_g);
Sensor_Status_t MPU_SelfTest(MPU9265_Handle_t *dev, float *accel_dev_pct, float *gyro_dev_pct);

Sensor_Status_t MPU_ReadRaw_Blocking(MPU9265_Handle_t *dev);
Sensor_Status_t MPU_ReadAll_DMA_Start(MPU9265_Handle_t *dev, DMA_Stream_TypeDef *dma_rx_stream, uint32_t dma_channel);
void            MPU_DMA_RxCpltCallback(MPU9265_Handle_t *dev);
void            MPU_EXTI_Callback(MPU9265_Handle_t *dev);

void            MPU_ParseRawToSI(MPU9265_Handle_t *dev, uint32_t timestamp_ms);
float           MPU_GetAccelMagnitude(const MPU9265_Data_t *data);
float           MPU_GetTempC(const MPU9265_Handle_t *dev);

Sensor_Status_t MPU_Mag_EnableBypass(MPU9265_Handle_t *dev, bool enable);
Sensor_Status_t MPU_Mag_Init(MPU9265_Handle_t *dev);
Sensor_Status_t MPU_Mag_ReadRaw(MPU9265_Handle_t *dev);
Sensor_Status_t MPU_Mag_Calibrate(MPU9265_Handle_t *dev, uint16_t num_samples);

#ifdef __cplusplus
}
#endif

#endif /* MPU6050_H */
