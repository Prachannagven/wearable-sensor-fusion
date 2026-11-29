#ifndef BMP280_H
#define BMP280_H

#ifdef __cplusplus
extern "C" {
#endif

#include "app_types.h"
#include "periph-drivers/i2c.h"

#define BMP280_I2C_ADDR_LOW   (0x76U << 1)
#define BMP280_I2C_ADDR_HIGH  (0x77U << 1)
#define BMP280_CHIP_ID        0x58U
#define BME280_CHIP_ID        0x60U
#define BMP280_DMA_BUF_LEN    6U

typedef enum {
    BMP280_MODE_SLEEP  = 0x00,
    BMP280_MODE_FORCED = 0x01,
    BMP280_MODE_NORMAL = 0x03
} BMP280_Mode_t;

typedef enum {
    BMP280_OSRS_SKIP = 0x00,
    BMP280_OSRS_X1   = 0x01,
    BMP280_OSRS_X2   = 0x02,
    BMP280_OSRS_X4   = 0x03,
    BMP280_OSRS_X8   = 0x04,
    BMP280_OSRS_X16  = 0x05
} BMP280_Oversampling_t;

typedef enum {
    BMP280_FILTER_OFF = 0x00,
    BMP280_FILTER_X2  = 0x01,
    BMP280_FILTER_X4  = 0x02,
    BMP280_FILTER_X8  = 0x03,
    BMP280_FILTER_X16 = 0x04
} BMP280_Filter_t;

typedef enum {
    BMP280_STANDBY_0_5MS  = 0x00,
    BMP280_STANDBY_62_5MS = 0x01,
    BMP280_STANDBY_125MS  = 0x02,
    BMP280_STANDBY_250MS  = 0x03,
    BMP280_STANDBY_500MS  = 0x04,
    BMP280_STANDBY_1000MS = 0x05,
    BMP280_STANDBY_2000MS = 0x06,
    BMP280_STANDBY_4000MS = 0x07
} BMP280_Standby_t;

typedef struct {
    uint16_t dig_T1;
    int16_t  dig_T2;
    int16_t  dig_T3;
    uint16_t dig_P1;
    int16_t  dig_P2;
    int16_t  dig_P3;
    int16_t  dig_P4;
    int16_t  dig_P5;
    int16_t  dig_P6;
    int16_t  dig_P7;
    int16_t  dig_P8;
    int16_t  dig_P9;
} BMP280_TrimParams_t;

typedef struct {
    BMP280_Mode_t         mode;
    BMP280_Oversampling_t osrs_t;
    BMP280_Oversampling_t osrs_p;
    BMP280_Filter_t       filter;
    BMP280_Standby_t      standby;
} BMP280_Config_t;

typedef struct {
    int32_t adc_p;
    int32_t adc_t;
} BMP280_RawData_t;

typedef struct {
    I2C_Bus_t          *bus;
    uint16_t            dev_addr;
    BMP280_TrimParams_t trim;
    BMP280_Config_t     config;
    BMP280_RawData_t    raw;
    BMP280_Data_t       data;
    int32_t             t_fine;
    float               ref_pressure_pa;
    uint8_t             dma_buf[BMP280_DMA_BUF_LEN];
    volatile bool       dma_busy;
    volatile bool       data_ready;
} BMP280_Handle_t;

Sensor_Status_t BMP280_Init(BMP280_Handle_t *dev, I2C_Bus_t *bus, uint16_t dev_addr, const BMP280_Config_t *cfg);
Sensor_Status_t BMP280_Reset(BMP280_Handle_t *dev);
Sensor_Status_t BMP280_ReadChipID(BMP280_Handle_t *dev, uint8_t *chip_id);
Sensor_Status_t BMP280_ReadCalibrationParams(BMP280_Handle_t *dev);
Sensor_Status_t BMP280_Configure(BMP280_Handle_t *dev, const BMP280_Config_t *cfg);
Sensor_Status_t BMP280_SetMode(BMP280_Handle_t *dev, BMP280_Mode_t mode);

Sensor_Status_t BMP280_TriggerForcedMeasurement(BMP280_Handle_t *dev);
/* Acquires and publishes one compensated, timestamped measurement. */
/* Acquire compensated pressure and temperature without legacy altitude. */
Sensor_Status_t BMP280_ReadPressureTemperature(BMP280_Handle_t *dev);
Sensor_Status_t BMP280_ReadSample(BMP280_Handle_t *dev);
Sensor_Status_t BMP280_ReadRaw_Blocking(BMP280_Handle_t *dev);
Sensor_Status_t BMP280_ReadRaw_DMA_Start(BMP280_Handle_t *dev, DMA_Stream_TypeDef *dma_rx_stream, uint32_t dma_channel);
void            BMP280_DMA_RxCpltCallback(BMP280_Handle_t *dev);

float           BMP280_CompensateTemp(BMP280_Handle_t *dev, int32_t adc_t);
float           BMP280_CompensatePressure(BMP280_Handle_t *dev, int32_t adc_p);
Sensor_Status_t BMP280_SetReferencePressure(BMP280_Handle_t *dev, uint16_t num_samples);
float           BMP280_GetRelativeAltitude(const BMP280_Handle_t *dev, float pressure_pa);
Sensor_Status_t BMP280_IsMeasuring(BMP280_Handle_t *dev, bool *is_measuring);

#ifdef __cplusplus
}
#endif

#endif /* BMP280_H */
