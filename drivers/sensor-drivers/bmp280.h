#ifndef BMP280_H
#define BMP280_H

#ifdef __cplusplus
extern "C" {
#endif

#include "sensor_types.h"

/* 8-bit shifted I2C addresses for STM32 HAL */
#define BMP280_I2C_ADDR_LOW   (0x76U << 1)
#define BMP280_I2C_ADDR_HIGH  (0x77U << 1)

#define BMP280_CHIP_ID        0x58U
#define BME280_CHIP_ID        0x60U

/* 6 bytes: Pressure(3) + Temp(3) */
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

/**
 * @brief Factory NVM trimming coefficients read once during init.
 */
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
    float    temp_c;
    float    pressure_pa;
    float    rel_altitude_m;
    uint32_t timestamp_ms;
} BMP280_Data_t;

typedef struct {
    I2C_HandleTypeDef  *hi2c;
    uint16_t            dev_addr;
    BMP280_TrimParams_t trim;
    BMP280_Config_t     config;
    BMP280_RawData_t    raw;
    BMP280_Data_t       data;
    int32_t             t_fine;          /* Bosch internal temp compensation state */
    float               ref_pressure_pa; /* Baseline P0 for h = 0 m */
    uint8_t             dma_buf[BMP280_DMA_BUF_LEN];
    volatile bool       dma_busy;
    volatile bool       data_ready;
} BMP280_Handle_t;

/* ==================== Init & Configuration ==================== */

/**
 * @brief Initialize BMP280: verify Chip ID, read 24-byte factory NVM calibration table,
 *        and write oversampling/filter/mode registers.
 */
Sensor_Status_t BMP280_Init(BMP280_Handle_t *dev, I2C_HandleTypeDef *hi2c, uint16_t dev_addr, const BMP280_Config_t *cfg);

/**
 * @brief Issue a software reset (write 0xB6 to register 0xE0) and wait for startup.
 */
Sensor_Status_t BMP280_Reset(BMP280_Handle_t *dev);

/**
 * @brief Read chip ID register (0xD0); expects 0x58 (BMP280) or 0x60 (BME280).
 */
Sensor_Status_t BMP280_ReadChipID(BMP280_Handle_t *dev, uint8_t *chip_id);

/**
 * @brief Read the 24 bytes of factory calibration coefficients (0x88..0x9F) into dev->trim.
 */
Sensor_Status_t BMP280_ReadCalibrationParams(BMP280_Handle_t *dev);

/**
 * @brief Write ctrl_meas and config registers (oversampling, IIR filter, standby time, mode).
 */
Sensor_Status_t BMP280_Configure(BMP280_Handle_t *dev, const BMP280_Config_t *cfg);

/**
 * @brief Change operating mode between SLEEP, FORCED (one-shot), and NORMAL (continuous).
 */
Sensor_Status_t BMP280_SetMode(BMP280_Handle_t *dev, BMP280_Mode_t mode);

/* ==================== Acquisition (Blocking & DMA) ==================== */

/**
 * @brief Trigger a single measurement when operating in FORCED mode.
 */
Sensor_Status_t BMP280_TriggerForcedMeasurement(BMP280_Handle_t *dev);

/**
 * @brief Perform a blocking 6-byte burst read (0xF7..0xFC) to fetch raw 20-bit pressure and temp.
 */
Sensor_Status_t BMP280_ReadRaw_Blocking(BMP280_Handle_t *dev);

/**
 * @brief Start a non-blocking 6-byte I2C DMA burst read into dev->dma_buf (call at ~25 Hz).
 */
Sensor_Status_t BMP280_ReadRaw_DMA_Start(BMP280_Handle_t *dev);

/**
 * @brief Call from HAL_I2C_MemRxCpltCallback() when the 6-byte DMA read completes.
 *        Unpacks 20-bit raw ADC values into dev->raw and sets data_ready = true.
 */
void            BMP280_DMA_RxCpltCallback(BMP280_Handle_t *dev);

/* ==================== Compensation & Altitude ==================== */

/**
 * @brief Apply Bosch datasheet temperature compensation formula. Must be called BEFORE
 *        BMP280_CompensatePressure() because it updates dev->t_fine. Returns temp in deg C.
 */
float           BMP280_CompensateTemp(BMP280_Handle_t *dev, int32_t adc_t);

/**
 * @brief Apply Bosch datasheet pressure compensation formula using dev->t_fine.
 *        Returns compensated atmospheric pressure in Pascals (Pa).
 */
float           BMP280_CompensatePressure(BMP280_Handle_t *dev, int32_t adc_p);

/**
 * @brief Average num_samples pressure readings at boot and store as dev->ref_pressure_pa (P0)
 *        to tare relative altitude to 0.0 m.
 */
Sensor_Status_t BMP280_SetReferencePressure(BMP280_Handle_t *dev, uint16_t num_samples);

/**
 * @brief Convert current pressure (Pa) to relative height (meters) vs. dev->ref_pressure_pa
 *        using the barometric hypsometric formula. Feeds the vertical Kalman filter.
 */
float           BMP280_GetRelativeAltitude(const BMP280_Handle_t *dev, float pressure_pa);

/**
 * @brief Check the sensor status register (0xF3) to see if an ADC conversion is currently running.
 */
Sensor_Status_t BMP280_IsMeasuring(BMP280_Handle_t *dev, bool *is_measuring);

#ifdef __cplusplus
}
#endif

#endif /* BMP280_H */
