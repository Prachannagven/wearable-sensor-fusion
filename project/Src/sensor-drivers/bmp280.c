#include "sensor-drivers/bmp280.h"
#include <math.h>
#include <string.h>

#define BMP280_REG_CALIB_START  0x88U
#define BMP280_REG_ID           0xD0U
#define BMP280_REG_RESET        0xE0U
#define BMP280_REG_STATUS       0xF3U
#define BMP280_REG_CTRL_MEAS    0xF4U
#define BMP280_REG_CONFIG       0xF5U
#define BMP280_REG_PRESS_MSB    0xF7U
#define BMP280_RESET_CMD        0xB6U

static Sensor_Status_t drv_to_sensor_status(Drv_Status_t st) {
    if (st == DRV_OK) return SENSOR_OK;
    if (st == DRV_TIMEOUT) return SENSOR_ERR_TIMEOUT;
    if (st == DRV_BUSY) return SENSOR_BUSY;
    if (st == DRV_PARAM) return SENSOR_ERR_PARAM;
    return SENSOR_ERR_BUS;
}

static void bmp_unpack_6bytes(BMP280_Handle_t *dev, const uint8_t *buf) {
    dev->raw.adc_p = (int32_t)(((uint32_t)buf[0] << 12) | ((uint32_t)buf[1] << 4) | ((uint32_t)buf[2] >> 4));
    dev->raw.adc_t = (int32_t)(((uint32_t)buf[3] << 12) | ((uint32_t)buf[4] << 4) | ((uint32_t)buf[5] >> 4));
}

Sensor_Status_t BMP280_Init(BMP280_Handle_t *dev, I2C_Bus_t *bus, uint16_t dev_addr, const BMP280_Config_t *cfg) {
    if (dev == NULL || bus == NULL || cfg == NULL) return SENSOR_ERR_PARAM;
    memset(dev, 0, sizeof(BMP280_Handle_t));
    dev->bus             = bus;
    dev->dev_addr        = dev_addr;
    dev->ref_pressure_pa = 101325.0f;

    uint8_t id = 0U;
    Sensor_Status_t st = BMP280_ReadChipID(dev, &id);
    if (st != SENSOR_OK) return st;
    if (id != BMP280_CHIP_ID && id != BME280_CHIP_ID) return SENSOR_ERR_ID;

    st = BMP280_Reset(dev);
    if (st != SENSOR_OK) return st;

    st = BMP280_ReadCalibrationParams(dev);
    if (st != SENSOR_OK) return st;

    return BMP280_Configure(dev, cfg);
}

Sensor_Status_t BMP280_Reset(BMP280_Handle_t *dev) {
    if (dev == NULL) return SENSOR_ERR_PARAM;
    uint8_t cmd = BMP280_RESET_CMD;
    Drv_Status_t st = I2C_MemWrite_Blocking(dev->bus, dev->dev_addr, BMP280_REG_RESET, &cmd, 1U);
    if (st != DRV_OK) return drv_to_sensor_status(st);
    Delay_ms(10U);
    return SENSOR_OK;
}

Sensor_Status_t BMP280_ReadChipID(BMP280_Handle_t *dev, uint8_t *chip_id) {
    if (dev == NULL || chip_id == NULL) return SENSOR_ERR_PARAM;
    return drv_to_sensor_status(I2C_MemRead_Blocking(dev->bus, dev->dev_addr, BMP280_REG_ID, chip_id, 1U));
}

Sensor_Status_t BMP280_ReadCalibrationParams(BMP280_Handle_t *dev) {
    if (dev == NULL) return SENSOR_ERR_PARAM;
    uint8_t cal[24];
    Drv_Status_t st = I2C_MemRead_Blocking(dev->bus, dev->dev_addr, BMP280_REG_CALIB_START, cal, 24U);
    if (st != DRV_OK) return drv_to_sensor_status(st);

    dev->trim.dig_T1 = (uint16_t)((uint16_t)cal[1]  << 8 | cal[0]);
    dev->trim.dig_T2 = (int16_t) ((uint16_t)cal[3]  << 8 | cal[2]);
    dev->trim.dig_T3 = (int16_t) ((uint16_t)cal[5]  << 8 | cal[4]);
    dev->trim.dig_P1 = (uint16_t)((uint16_t)cal[7]  << 8 | cal[6]);
    dev->trim.dig_P2 = (int16_t) ((uint16_t)cal[9]  << 8 | cal[8]);
    dev->trim.dig_P3 = (int16_t) ((uint16_t)cal[11] << 8 | cal[10]);
    dev->trim.dig_P4 = (int16_t) ((uint16_t)cal[13] << 8 | cal[12]);
    dev->trim.dig_P5 = (int16_t) ((uint16_t)cal[15] << 8 | cal[14]);
    dev->trim.dig_P6 = (int16_t) ((uint16_t)cal[17] << 8 | cal[16]);
    dev->trim.dig_P7 = (int16_t) ((uint16_t)cal[19] << 8 | cal[18]);
    dev->trim.dig_P8 = (int16_t) ((uint16_t)cal[21] << 8 | cal[20]);
    dev->trim.dig_P9 = (int16_t) ((uint16_t)cal[23] << 8 | cal[22]);
    return SENSOR_OK;
}

Sensor_Status_t BMP280_Configure(BMP280_Handle_t *dev, const BMP280_Config_t *cfg) {
    if (dev == NULL || cfg == NULL) return SENSOR_ERR_PARAM;
    uint8_t sleep_cmd = 0x00U;
    if (I2C_MemWrite_Blocking(dev->bus, dev->dev_addr, BMP280_REG_CTRL_MEAS, &sleep_cmd, 1U) != DRV_OK) return SENSOR_ERR_BUS;

    uint8_t reg_cfg  = (uint8_t)(((uint8_t)cfg->standby << 5) | ((uint8_t)cfg->filter << 2));
    uint8_t reg_meas = (uint8_t)(((uint8_t)cfg->osrs_t  << 5) | ((uint8_t)cfg->osrs_p << 2) | (uint8_t)cfg->mode);

    if (I2C_MemWrite_Blocking(dev->bus, dev->dev_addr, BMP280_REG_CONFIG, &reg_cfg, 1U) != DRV_OK) return SENSOR_ERR_BUS;
    if (I2C_MemWrite_Blocking(dev->bus, dev->dev_addr, BMP280_REG_CTRL_MEAS, &reg_meas, 1U) != DRV_OK) return SENSOR_ERR_BUS;
    dev->config = *cfg;
    return SENSOR_OK;
}

Sensor_Status_t BMP280_SetMode(BMP280_Handle_t *dev, BMP280_Mode_t mode) {
    if (dev == NULL) return SENSOR_ERR_PARAM;
    dev->config.mode = mode;
    uint8_t reg_meas = (uint8_t)(((uint8_t)dev->config.osrs_t << 5) |
                                 ((uint8_t)dev->config.osrs_p << 2) |
                                 (uint8_t)mode);
    return drv_to_sensor_status(I2C_MemWrite_Blocking(dev->bus, dev->dev_addr, BMP280_REG_CTRL_MEAS, &reg_meas, 1U));
}

Sensor_Status_t BMP280_TriggerForcedMeasurement(BMP280_Handle_t *dev) {
    return BMP280_SetMode(dev, BMP280_MODE_FORCED);
}

Sensor_Status_t BMP280_ReadPressureTemperature(BMP280_Handle_t *dev) {
    if (dev == NULL) return SENSOR_ERR_PARAM;
    dev->data.valid = false;
    dev->data.altitude_valid = false;
    Sensor_Status_t st = BMP280_ReadRaw_Blocking(dev);
    if (st != SENSOR_OK) return st;
    if (dev->raw.adc_p == 0x80000 || dev->raw.adc_t == 0x80000)
        return SENSOR_ERR_NOT_READY;
    dev->data.timestamp_ms = GetTick_ms();
    (void)BMP280_CompensateTemp(dev, dev->raw.adc_t);
    if (BMP280_CompensatePressure(dev, dev->raw.adc_p) <= 0.0f) return SENSOR_ERR_NOT_READY;
    dev->data.valid = true;
    return SENSOR_OK;
}

Sensor_Status_t BMP280_ReadSample(BMP280_Handle_t *dev) {
    const Sensor_Status_t status = BMP280_ReadPressureTemperature(dev);
    if (status != SENSOR_OK) return status;
    if (dev->ref_pressure_pa > 0.0f) {
        dev->data.rel_altitude_m = BMP280_GetRelativeAltitude(dev, dev->data.pressure_pa);
        dev->data.altitude_valid = true;
    }
    return SENSOR_OK;
}

Sensor_Status_t BMP280_ReadRaw_Blocking(BMP280_Handle_t *dev) {
    if (dev == NULL) return SENSOR_ERR_PARAM;
    uint8_t buf[BMP280_DMA_BUF_LEN];
    Drv_Status_t st = I2C_MemRead_Blocking(dev->bus, dev->dev_addr, BMP280_REG_PRESS_MSB, buf, BMP280_DMA_BUF_LEN);
    if (st != DRV_OK) return drv_to_sensor_status(st);
    bmp_unpack_6bytes(dev, buf);
    dev->data_ready = true;
    return SENSOR_OK;
}

Sensor_Status_t BMP280_ReadRaw_DMA_Start(BMP280_Handle_t *dev, DMA_Stream_TypeDef *dma_rx_stream, uint32_t dma_channel) {
    if (dev == NULL || dma_rx_stream == NULL) return SENSOR_ERR_PARAM;
    if (dev->dma_busy) return SENSOR_BUSY;
    dev->dma_busy = true;
    Drv_Status_t st = I2C_MemRead_DMA_Start(dev->bus, dma_rx_stream, dma_channel,
                                            dev->dev_addr, BMP280_REG_PRESS_MSB,
                                            dev->dma_buf, BMP280_DMA_BUF_LEN);
    if (st != DRV_OK) {
        dev->dma_busy = false;
        return drv_to_sensor_status(st);
    }
    return SENSOR_OK;
}

void BMP280_DMA_RxCpltCallback(BMP280_Handle_t *dev) {
    if (dev == NULL) return;
    I2C_DMA_RxComplete(dev->bus);
    bmp_unpack_6bytes(dev, dev->dma_buf);
    dev->dma_busy   = false;
    dev->data_ready = true;
}

float BMP280_CompensateTemp(BMP280_Handle_t *dev, int32_t adc_t) {
    if (dev == NULL) return 0.0f;
    const int64_t d1 = (adc_t >> 3) - 2LL * dev->trim.dig_T1;
    const int64_t d2 = (adc_t >> 4) - dev->trim.dig_T1;
    const int32_t var1 = (int32_t)((d1 * dev->trim.dig_T2) >> 11);
    const int32_t var2 = (int32_t)((((d2 * d2) >> 12) * dev->trim.dig_T3) >> 14);

    dev->t_fine = var1 + var2;
    dev->data.temp_c = (float)((dev->t_fine * 5 + 128) >> 8) * 0.01f;
    return dev->data.temp_c;
}

float BMP280_CompensatePressure(BMP280_Handle_t *dev, int32_t adc_p) {
    if (dev == NULL) return 0.0f;
    int64_t var1 = ((int64_t)dev->t_fine) - 128000LL;
    int64_t var2 = var1 * var1 * (int64_t)dev->trim.dig_P6;
    var2 += (var1 * dev->trim.dig_P5 * 131072LL);
    var2 += (dev->trim.dig_P4 * 34359738368LL);
    var1 = ((var1 * var1 * (int64_t)dev->trim.dig_P3) >> 8) + (var1 * dev->trim.dig_P2 * 4096LL);
    var1 = (((((int64_t)1) << 47) + var1)) * ((int64_t)dev->trim.dig_P1) >> 33;
    if (var1 == 0LL) return 0.0f;

    int64_t p = 1048576LL - (int64_t)adc_p;
    p = (((p << 31) - var2) * 3125LL) / var1;
    var1 = (((int64_t)dev->trim.dig_P9) * (p >> 13) * (p >> 13)) >> 25;
    var2 = (((int64_t)dev->trim.dig_P8) * p) >> 19;
    p = ((p + var1 + var2) >> 8) + (dev->trim.dig_P7 * 16LL);

    dev->data.pressure_pa = (float)p / 256.0f;
    return dev->data.pressure_pa;
}

Sensor_Status_t BMP280_SetReferencePressure(BMP280_Handle_t *dev, uint16_t num_samples) {
    if (dev == NULL || num_samples == 0U) return SENSOR_ERR_PARAM;
    double sum_p = 0.0;
    for (uint16_t i = 0U; i < num_samples; i++) {
        Sensor_Status_t st = BMP280_ReadRaw_Blocking(dev);
        if (st != SENSOR_OK) return st;
        (void)BMP280_CompensateTemp(dev, dev->raw.adc_t);
        sum_p += (double)BMP280_CompensatePressure(dev, dev->raw.adc_p);
        Delay_ms(40U);
    }
    dev->ref_pressure_pa = (float)(sum_p / (double)num_samples);
    return SENSOR_OK;
}

float BMP280_GetRelativeAltitude(const BMP280_Handle_t *dev, float pressure_pa) {
    if (dev == NULL || dev->ref_pressure_pa <= 0.0f || pressure_pa <= 0.0f) return 0.0f;
    return 44330.0f * (1.0f - powf(pressure_pa / dev->ref_pressure_pa, 0.19029495f));
}

Sensor_Status_t BMP280_IsMeasuring(BMP280_Handle_t *dev, bool *is_measuring) {
    if (dev == NULL || is_measuring == NULL) return SENSOR_ERR_PARAM;
    uint8_t status = 0U;
    Drv_Status_t st = I2C_MemRead_Blocking(dev->bus, dev->dev_addr, BMP280_REG_STATUS, &status, 1U);
    if (st != DRV_OK) return drv_to_sensor_status(st);
    *is_measuring = ((status & 0x08U) != 0U);
    return SENSOR_OK;
}
