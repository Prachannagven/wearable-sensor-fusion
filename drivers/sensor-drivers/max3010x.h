#ifndef MAX3010X_H
#define MAX3010X_H

#ifdef __cplusplus
extern "C" {
#endif

#include "sensor_types.h"

/* 8-bit shifted I2C address for STM32 HAL */
#define MAX3010X_I2C_ADDR       (0x57U << 1)
#define MAX3010X_RING_BUF_SIZE  32U
#define MAX3010X_DMA_BUF_LEN    24U /* Up to 4 samples x 6 bytes (MAX30102) */

typedef enum {
    MAX_VARIANT_30100 = 0,
    MAX_VARIANT_30102 = 1
} MAX3010X_Variant_t;

typedef enum {
    MAX_MODE_HR_ONLY   = 0x02,
    MAX_MODE_SPO2      = 0x03,
    MAX_MODE_MULTI_LED = 0x07
} MAX3010X_Mode_t;

typedef enum {
    MAX_SR_50HZ   = 0,
    MAX_SR_100HZ  = 1,
    MAX_SR_200HZ  = 2,
    MAX_SR_400HZ  = 3,
    MAX_SR_800HZ  = 4,
    MAX_SR_1000HZ = 5
} MAX3010X_SampleRate_t;

typedef enum {
    MAX_PW_69US  = 0, /* 15-bit ADC on MAX30102 */
    MAX_PW_118US = 1, /* 16-bit */
    MAX_PW_215US = 2, /* 17-bit */
    MAX_PW_411US = 3  /* 18-bit */
} MAX3010X_PulseWidth_t;

typedef enum {
    MAX_ADC_2048NA  = 0,
    MAX_ADC_4096NA  = 1,
    MAX_ADC_8192NA  = 2,
    MAX_ADC_16384NA = 3
} MAX3010X_ADCRange_t;

typedef enum {
    MAX_AVG_1  = 0,
    MAX_AVG_2  = 1,
    MAX_AVG_4  = 2,
    MAX_AVG_8  = 3,
    MAX_AVG_16 = 4,
    MAX_AVG_32 = 5
} MAX3010X_SampleAvg_t;

typedef struct {
    MAX3010X_Variant_t    variant;
    MAX3010X_Mode_t       mode;
    uint8_t               red_led_pa;      /* LED pulse amplitude register value */
    uint8_t               ir_led_pa;       /* LED pulse amplitude register value */
    MAX3010X_SampleRate_t sample_rate;
    MAX3010X_PulseWidth_t pulse_width;
    MAX3010X_ADCRange_t   adc_range;
    MAX3010X_SampleAvg_t  sample_avg;
    bool                  fifo_rollover;
} MAX3010X_Config_t;

typedef struct {
    uint32_t red;
    uint32_t ir;
    uint32_t timestamp_ms;
} MAX3010X_Sample_t;

typedef struct {
    I2C_HandleTypeDef *hi2c;
    uint16_t           dev_addr;
    MAX3010X_Config_t  config;
    MAX3010X_Sample_t  ring_buf[MAX3010X_RING_BUF_SIZE];
    volatile uint8_t   ring_head;
    volatile uint8_t   ring_tail;
    uint8_t            dma_buf[MAX3010X_DMA_BUF_LEN];
    uint8_t            dma_num_samples;
    uint32_t           contact_ir_thresh;
    bool               finger_detected;
    volatile bool      dma_busy;
    volatile bool      data_ready;
} MAX3010X_Handle_t;

/* ==================== Init & Configuration ==================== */

/**
 * @brief Reset sensor, verify Part ID (0x11 for MAX30100, 0x15 for MAX30102), configure
 *        FIFO, LED currents, sample rate, ADC range, and clear FIFO pointers.
 */
Sensor_Status_t MAX_Init(MAX3010X_Handle_t *dev, I2C_HandleTypeDef *hi2c, const MAX3010X_Config_t *cfg);

/**
 * @brief Trigger software reset bit in Mode Config register and wait for it to self-clear.
 */
Sensor_Status_t MAX_SoftReset(MAX3010X_Handle_t *dev);

/**
 * @brief Read Part ID register (0xFF) to confirm I2C link and chip variant.
 */
Sensor_Status_t MAX_ReadPartID(MAX3010X_Handle_t *dev, uint8_t *part_id);

/**
 * @brief Read silicon Revision ID register (0xFE).
 */
Sensor_Status_t MAX_ReadRevID(MAX3010X_Handle_t *dev, uint8_t *rev_id);

/**
 * @brief Set operating mode: Heart-Rate only (IR LED) or SpO2 (Red + IR LEDs).
 */
Sensor_Status_t MAX_SetMode(MAX3010X_Handle_t *dev, MAX3010X_Mode_t mode);

/**
 * @brief Set Red and IR LED drive currents to balance PPG signal amplitude without saturating ADC.
 */
Sensor_Status_t MAX_SetLEDCurrent(MAX3010X_Handle_t *dev, uint8_t red_pa, uint8_t ir_pa);

/**
 * @brief Set optical sampling rate (e.g., 100 Hz to stay synchronized with the IMU loop).
 */
Sensor_Status_t MAX_SetSampleRate(MAX3010X_Handle_t *dev, MAX3010X_SampleRate_t sr);

/**
 * @brief Set LED pulse width, which also selects ADC bit resolution (15-bit to 18-bit on MAX30102).
 */
Sensor_Status_t MAX_SetPulseWidth(MAX3010X_Handle_t *dev, MAX3010X_PulseWidth_t pw);

/**
 * @brief Set photodiode ADC full-scale current range (2048 nA to 16384 nA).
 */
Sensor_Status_t MAX_SetADCRange(MAX3010X_Handle_t *dev, MAX3010X_ADCRange_t range);

/**
 * @brief Configure onboard FIFO hardware sample averaging, rollover enable, and almost-full threshold.
 */
Sensor_Status_t MAX_ConfigureFIFO(MAX3010X_Handle_t *dev, MAX3010X_SampleAvg_t avg, bool rollover, uint8_t almost_full);

/**
 * @brief Put the sensor into low-power shutdown (turns off LEDs while retaining register settings).
 */
Sensor_Status_t MAX_Shutdown(MAX3010X_Handle_t *dev);

/**
 * @brief Exit low-power shutdown and resume optical sampling.
 */
Sensor_Status_t MAX_WakeUp(MAX3010X_Handle_t *dev);

/* ==================== FIFO & Acquisition ==================== */

/**
 * @brief Reset FIFO write pointer, read pointer, and overflow counter to zero.
 */
Sensor_Status_t MAX_ClearFIFO(MAX3010X_Handle_t *dev);

/**
 * @brief Read FIFO_WR_PTR and FIFO_RD_PTR to calculate how many unread samples are waiting.
 */
Sensor_Status_t MAX_GetAvailableSamples(MAX3010X_Handle_t *dev, uint8_t *count);

/**
 * @brief Perform a blocking I2C read of one Red+IR sample from the FIFO data register.
 */
Sensor_Status_t MAX_ReadFIFOSample_Blocking(MAX3010X_Handle_t *dev, MAX3010X_Sample_t *sample);

/**
 * @brief Start a non-blocking I2C DMA burst read of num_samples (max 4) from the FIFO register.
 */
Sensor_Status_t MAX_ReadFIFOBurst_DMA_Start(MAX3010X_Handle_t *dev, uint8_t num_samples);

/**
 * @brief Call from HAL_I2C_MemRxCpltCallback() when the FIFO DMA burst finishes.
 *        Unpacks 18-bit (30102) or 16-bit (30100) samples and pushes them into dev->ring_buf.
 */
void            MAX_DMA_RxCpltCallback(MAX3010X_Handle_t *dev, uint32_t timestamp_ms);

/**
 * @brief Pop the oldest unread Red+IR sample from dev->ring_buf for the NLMS filter & HR estimator.
 *        Returns false if the ring buffer is empty.
 */
bool            MAX_PopSample(MAX3010X_Handle_t *dev, MAX3010X_Sample_t *out_sample);

/* ==================== Diagnostics & Contact ==================== */

/**
 * @brief Read and clear interrupt status flags (FIFO almost full, new data ready, ambient overflow).
 */
Sensor_Status_t MAX_ReadInterruptStatus(MAX3010X_Handle_t *dev, uint16_t *status_flags);

/**
 * @brief Trigger and read the internal die temperature sensor (deg C) for SpO2 calibration.
 */
Sensor_Status_t MAX_ReadDieTemp(MAX3010X_Handle_t *dev, float *temp_c);

/**
 * @brief Compare raw IR DC level against dev->contact_ir_thresh to detect skin/finger contact.
 *        Updates dev->finger_detected and returns true if contact is valid.
 */
bool            MAX_CheckFingerContact(MAX3010X_Handle_t *dev, uint32_t ir_sample);

/**
 * @brief Return a 0.0..1.0 signal quality metric (checks for ADC saturation or weak perfusion).
 */
float           MAX_GetSignalQuality(const MAX3010X_Handle_t *dev);

#ifdef __cplusplus
}
#endif

#endif /* MAX3010X_H */
