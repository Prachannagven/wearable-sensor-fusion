#ifndef MAX30100_H
#define MAX30100_H

#ifdef __cplusplus
extern "C" {
#endif

#include "app_types.h"

/* Read up to four queued samples, oldest first. The acquisition owner sets their timestamps. */
#include "periph-drivers/i2c.h"

#define MAX3010X_I2C_ADDR       (0x57U << 1)
#define MAX3010X_RING_BUF_SIZE  32U
#define MAX3010X_DMA_BUF_LEN    24U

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
    MAX_PW_69US  = 0,
    MAX_PW_118US = 1,
    MAX_PW_215US = 2,
    MAX_PW_411US = 3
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
    uint8_t               red_led_pa;
    uint8_t               ir_led_pa;
    MAX3010X_SampleRate_t sample_rate;
    MAX3010X_PulseWidth_t pulse_width;
    MAX3010X_ADCRange_t   adc_range;
    MAX3010X_SampleAvg_t  sample_avg;
    bool                  fifo_rollover;
} MAX3010X_Config_t;

typedef PPG_Data_t MAX3010X_Sample_t;

typedef struct {
    I2C_Bus_t        *bus;
    uint16_t          dev_addr;
    MAX3010X_Config_t config;
    MAX3010X_Sample_t ring_buf[MAX3010X_RING_BUF_SIZE];
    volatile uint8_t  ring_head;
    volatile uint8_t  ring_tail;
    uint8_t           dma_buf[MAX3010X_DMA_BUF_LEN];
    uint8_t           dma_num_samples;
    uint32_t          contact_ir_thresh;
    bool              finger_detected;
    uint8_t           init_step;   /* last MAX_Init step reached: 0=ID 1=reset 2=FIFO 3=ADC 4=rate 5=pw 6=LED 7=clrFIFO 8=mode 9=OK */
    volatile bool     dma_busy;
    volatile bool     data_ready;
    bool              fifo_clear_pending;
    uint32_t fifo_overflows; /* Observed FIFO loss events. */
} MAX3010X_Handle_t;

Sensor_Status_t MAX_Init(MAX3010X_Handle_t *dev, I2C_Bus_t *bus, const MAX3010X_Config_t *cfg);
Sensor_Status_t MAX_SoftReset(MAX3010X_Handle_t *dev);
Sensor_Status_t MAX_ReadPartID(MAX3010X_Handle_t *dev, uint8_t *part_id);
Sensor_Status_t MAX_ReadRevID(MAX3010X_Handle_t *dev, uint8_t *rev_id);
Sensor_Status_t MAX_SetMode(MAX3010X_Handle_t *dev, MAX3010X_Mode_t mode);
Sensor_Status_t MAX_SetLEDCurrent(MAX3010X_Handle_t *dev, uint8_t red_pa, uint8_t ir_pa);
Sensor_Status_t MAX_SetSampleRate(MAX3010X_Handle_t *dev, MAX3010X_SampleRate_t sr);
Sensor_Status_t MAX_SetPulseWidth(MAX3010X_Handle_t *dev, MAX3010X_PulseWidth_t pw);
Sensor_Status_t MAX_SetADCRange(MAX3010X_Handle_t *dev, MAX3010X_ADCRange_t range);
Sensor_Status_t MAX_ConfigureFIFO(MAX3010X_Handle_t *dev, MAX3010X_SampleAvg_t avg, bool rollover, uint8_t almost_full);
Sensor_Status_t MAX_Shutdown(MAX3010X_Handle_t *dev);
Sensor_Status_t MAX_WakeUp(MAX3010X_Handle_t *dev);

Sensor_Status_t MAX_ClearFIFO(MAX3010X_Handle_t *dev);
Sensor_Status_t MAX_GetAvailableSamples(MAX3010X_Handle_t *dev, uint8_t *count);
Sensor_Status_t MAX_ReadFIFOSample_Blocking(MAX3010X_Handle_t *dev, MAX3010X_Sample_t *sample);
/* Skips any backlog and returns the NEWEST sample in the FIFO (use when polling slower than the sample rate). */
Sensor_Status_t MAX_ReadLatestSample_Blocking(MAX3010X_Handle_t *dev, MAX3010X_Sample_t *sample);
Sensor_Status_t MAX_ReadFIFOBurst_DMA_Start(MAX3010X_Handle_t *dev, DMA_Stream_TypeDef *dma_rx_stream,
                                            uint32_t dma_channel, uint8_t num_samples);
void            MAX_DMA_RxCpltCallback(MAX3010X_Handle_t *dev, uint32_t timestamp_ms);
bool            MAX_PopSample(MAX3010X_Handle_t *dev, MAX3010X_Sample_t *out_sample);

Sensor_Status_t MAX_ReadInterruptStatus(MAX3010X_Handle_t *dev, uint16_t *status_flags);
Sensor_Status_t MAX_ReadDieTemp(MAX3010X_Handle_t *dev, float *temp_c);
Sensor_Status_t MAX_ReadFIFOBatch(MAX3010X_Handle_t *dev, PPG_Data_t *samples,
                                 uint8_t capacity, uint8_t *count);
bool            MAX_CheckFingerContact(MAX3010X_Handle_t *dev, uint32_t ir_sample);
float           MAX_GetSignalQuality(const MAX3010X_Handle_t *dev);

#ifdef __cplusplus
}
#endif

#endif /* MAX30100_H */
