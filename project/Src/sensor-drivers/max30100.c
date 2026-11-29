#include "sensor-drivers/max30100.h"
#include <string.h>

#define MAX_REG_INT_STATUS_1      0x00U
#define MAX_REG_FIFO_WR_PTR_30100 0x02U
#define MAX_REG_FIFO_RD_PTR_30100 0x04U
#define MAX_REG_FIFO_DATA_30100   0x05U
#define MAX_REG_MODE_CFG_30100    0x06U
#define MAX_REG_SPO2_CFG_30100    0x07U
#define MAX_REG_LED_CFG_30100     0x09U
#define MAX30100_SPO2_HI_RES      0x40U

#define MAX_REG_FIFO_WR_PTR_30102 0x04U
#define MAX_REG_FIFO_RD_PTR_30102 0x06U
#define MAX_REG_FIFO_DATA_30102   0x07U
#define MAX_REG_FIFO_CFG_30102    0x08U
#define MAX_REG_MODE_CFG_30102    0x09U
#define MAX_REG_SPO2_CFG_30102    0x0AU
#define MAX_REG_LED1_PA_30102     0x0CU
#define MAX_REG_LED2_PA_30102     0x0DU
#define MAX_REG_TEMP_INT_30102    0x1FU
#define MAX_REG_TEMP_CFG_30102    0x21U

#define MAX_REG_REV_ID            0xFEU
#define MAX_REG_PART_ID           0xFFU
#define MAX30100_PART_ID_VAL      0x11U
#define MAX30102_PART_ID_VAL      0x15U

static Sensor_Status_t drv_to_sensor_status(Drv_Status_t st) {
    if (st == DRV_OK) return SENSOR_OK;
    if (st == DRV_TIMEOUT) return SENSOR_ERR_TIMEOUT;
    if (st == DRV_BUSY) return SENSOR_BUSY;
    if (st == DRV_PARAM) return SENSOR_ERR_PARAM;
    return SENSOR_ERR_BUS;
}

static Sensor_Status_t max_write_reg(MAX3010X_Handle_t *dev, uint8_t reg, uint8_t val) {
    Sensor_Status_t st = SENSOR_ERR_BUS;
    for (uint8_t n = 0U; n < 3U; n++) {      /* register writes are idempotent -> safe to retry a NACK */
        st = drv_to_sensor_status(I2C_MemWrite_Blocking(dev->bus, dev->dev_addr, reg, &val, 1U));
        if (st != SENSOR_ERR_BUS) break;
        Delay_ms(2U);
    }
    return st;
}

static Sensor_Status_t max_read_regs(MAX3010X_Handle_t *dev, uint8_t reg, uint8_t *buf, uint16_t len) {
    return drv_to_sensor_status(I2C_MemRead_Blocking(dev->bus, dev->dev_addr, reg, buf, len));
}

static uint8_t max_bytes_per_sample(const MAX3010X_Handle_t *dev) {
    if (dev->config.variant == MAX_VARIANT_30100) return 4U;
    return (dev->config.mode == MAX_MODE_HR_ONLY) ? 3U : 6U;
}

static void max_push_sample(MAX3010X_Handle_t *dev, const MAX3010X_Sample_t *sample) {
    uint8_t next = (uint8_t)((dev->ring_head + 1U) % MAX3010X_RING_BUF_SIZE);
    if (next == dev->ring_tail) {
        dev->ring_tail = (uint8_t)((dev->ring_tail + 1U) % MAX3010X_RING_BUF_SIZE);
    }
    dev->ring_buf[dev->ring_head] = *sample;
    dev->ring_head = next;
}

Sensor_Status_t MAX_Init(MAX3010X_Handle_t *dev, I2C_Bus_t *bus, const MAX3010X_Config_t *cfg) {
    if (dev == NULL || bus == NULL || cfg == NULL) return SENSOR_ERR_PARAM;
    memset(dev, 0, sizeof(MAX3010X_Handle_t));
    dev->bus               = bus;
    dev->dev_addr          = MAX3010X_I2C_ADDR;
    dev->config            = *cfg;
    dev->contact_ir_thresh = (cfg->variant == MAX_VARIANT_30102) ? 50000U : 10000U;

    /* The very first transfer after bus init can fail (device still powering up / glitch on the first START).
     * Probe up to 3 times, re-initialising the bus between attempts, before giving up. */
    uint8_t part_id = 0U;
    Sensor_Status_t st = SENSOR_ERR_BUS;
    for (uint8_t n = 0U; n < 3U; n++) {
        st = MAX_ReadPartID(dev, &part_id);
        if (st == SENSOR_OK) break;
        I2C_Bus_Recover(bus);
        Delay_ms(10U);
    }
    if (st != SENSOR_OK) return st;
    if ((cfg->variant == MAX_VARIANT_30100 && part_id != MAX30100_PART_ID_VAL) ||
        (cfg->variant == MAX_VARIANT_30102 && part_id != MAX30102_PART_ID_VAL)) {
        return SENSOR_ERR_ID;
    }

    dev->init_step = 1U; st = MAX_SoftReset(dev);
    if (st != SENSOR_OK) return st;
    dev->init_step = 2U; st = MAX_ConfigureFIFO(dev, cfg->sample_avg, cfg->fifo_rollover, 0x0FU);
    if (st != SENSOR_OK) return st;
    dev->init_step = 3U; st = MAX_SetADCRange(dev, cfg->adc_range);
    if (st != SENSOR_OK) return st;
    dev->init_step = 4U; st = MAX_SetSampleRate(dev, cfg->sample_rate);
    if (st != SENSOR_OK) return st;
    dev->init_step = 5U; st = MAX_SetPulseWidth(dev, cfg->pulse_width);
    if (st != SENSOR_OK) return st;
    dev->init_step = 6U; st = MAX_SetLEDCurrent(dev, cfg->red_led_pa, cfg->ir_led_pa);
    if (st != SENSOR_OK) return st;
    dev->init_step = 7U; st = MAX_ClearFIFO(dev);
    if (st != SENSOR_OK) return st;
    dev->init_step = 8U; st = MAX_SetMode(dev, cfg->mode);
    if (st == SENSOR_OK) dev->init_step = 9U;
    return st;
}

Sensor_Status_t MAX_SoftReset(MAX3010X_Handle_t *dev) {
    if (dev == NULL) return SENSOR_ERR_PARAM;
    uint8_t reg = (dev->config.variant == MAX_VARIANT_30102) ? MAX_REG_MODE_CFG_30102 : MAX_REG_MODE_CFG_30100;
    Sensor_Status_t st = max_write_reg(dev, reg, 0x40U);
    if (st != SENSOR_OK) return st;

    /* FIX: the original polled immediately and aborted on the first NACK. The chip does not answer on I2C
     * while it is resetting, so that NACK was reported as a bus error (-1). Give it time, and treat a NACK
     * during the poll as "still resetting" until the 100 ms deadline. */
    Delay_ms(10U);
    uint32_t start = GetTick_ms();
    for (;;) {
        uint8_t val = 0x40U;
        st = max_read_regs(dev, reg, &val, 1U);
        if (st == SENSOR_OK && (val & 0x40U) == 0U) return SENSOR_OK;
        if ((GetTick_ms() - start) > 100U) return (st == SENSOR_OK) ? SENSOR_ERR_TIMEOUT : st;
        Delay_ms(2U);
    }
}

Sensor_Status_t MAX_ReadPartID(MAX3010X_Handle_t *dev, uint8_t *part_id) {
    if (dev == NULL || part_id == NULL) return SENSOR_ERR_PARAM;
    return max_read_regs(dev, MAX_REG_PART_ID, part_id, 1U);
}

Sensor_Status_t MAX_ReadRevID(MAX3010X_Handle_t *dev, uint8_t *rev_id) {
    if (dev == NULL || rev_id == NULL) return SENSOR_ERR_PARAM;
    return max_read_regs(dev, MAX_REG_REV_ID, rev_id, 1U);
}

Sensor_Status_t MAX_SetMode(MAX3010X_Handle_t *dev, MAX3010X_Mode_t mode) {
    if (dev == NULL) return SENSOR_ERR_PARAM;
    uint8_t reg = (dev->config.variant == MAX_VARIANT_30102) ? MAX_REG_MODE_CFG_30102 : MAX_REG_MODE_CFG_30100;
    Sensor_Status_t st = max_write_reg(dev, reg, (uint8_t)mode & 0x07U);
    if (st == SENSOR_OK) dev->config.mode = mode;
    return st;
}

Sensor_Status_t MAX_SetLEDCurrent(MAX3010X_Handle_t *dev, uint8_t red_pa, uint8_t ir_pa) {
    if (dev == NULL) return SENSOR_ERR_PARAM;
    Sensor_Status_t st;
    if (dev->config.variant == MAX_VARIANT_30102) {
        st = max_write_reg(dev, MAX_REG_LED1_PA_30102, red_pa);
        if (st != SENSOR_OK) return st;
        st = max_write_reg(dev, MAX_REG_LED2_PA_30102, ir_pa);
    } else {
        st = max_write_reg(dev, MAX_REG_LED_CFG_30100, (uint8_t)(((red_pa & 0x0FU) << 4) | (ir_pa & 0x0FU)));
    }
    if (st == SENSOR_OK) { dev->config.red_led_pa = red_pa; dev->config.ir_led_pa = ir_pa; }
    return st;
}

static Sensor_Status_t max_update_spo2_reg(MAX3010X_Handle_t *dev) {
    const bool is30102 = dev->config.variant == MAX_VARIANT_30102;
    const uint8_t reg = is30102 ? MAX_REG_SPO2_CFG_30102 : MAX_REG_SPO2_CFG_30100;
    const uint8_t adc_config = is30102 ? (uint8_t)(((uint8_t)dev->config.adc_range & 0x03U) << 5)
                                      : MAX30100_SPO2_HI_RES;
    const uint8_t val = (uint8_t)(adc_config | (((uint8_t)dev->config.sample_rate & 0x07U) << 2) |
                                  ((uint8_t)dev->config.pulse_width & 0x03U));
    return max_write_reg(dev, reg, val);
}

Sensor_Status_t MAX_SetSampleRate(MAX3010X_Handle_t *dev, MAX3010X_SampleRate_t sr) {
    if (dev == NULL) return SENSOR_ERR_PARAM;
    dev->config.sample_rate = sr;
    return max_update_spo2_reg(dev);
}

Sensor_Status_t MAX_SetPulseWidth(MAX3010X_Handle_t *dev, MAX3010X_PulseWidth_t pw) {
    if (dev == NULL) return SENSOR_ERR_PARAM;
    dev->config.pulse_width = pw;
    return max_update_spo2_reg(dev);
}

Sensor_Status_t MAX_SetADCRange(MAX3010X_Handle_t *dev, MAX3010X_ADCRange_t range) {
    if (dev == NULL) return SENSOR_ERR_PARAM;
    dev->config.adc_range = range;
    return max_update_spo2_reg(dev);
}

Sensor_Status_t MAX_ConfigureFIFO(MAX3010X_Handle_t *dev, MAX3010X_SampleAvg_t avg, bool rollover, uint8_t almost_full) {
    if (dev == NULL) return SENSOR_ERR_PARAM;
    dev->config.sample_avg = avg;
    dev->config.fifo_rollover = rollover;
    if (dev->config.variant == MAX_VARIANT_30100) return SENSOR_OK;
    uint8_t val = (uint8_t)((((uint8_t)avg & 0x07U) << 5) | (rollover ? 0x10U : 0x00U) | (almost_full & 0x0FU));
    return max_write_reg(dev, MAX_REG_FIFO_CFG_30102, val);
}

Sensor_Status_t MAX_Shutdown(MAX3010X_Handle_t *dev) {
    if (dev == NULL) return SENSOR_ERR_PARAM;
    uint8_t reg = (dev->config.variant == MAX_VARIANT_30102) ? MAX_REG_MODE_CFG_30102 : MAX_REG_MODE_CFG_30100;
    uint8_t val = 0U;
    Sensor_Status_t st = max_read_regs(dev, reg, &val, 1U);
    return (st != SENSOR_OK) ? st : max_write_reg(dev, reg, val | 0x80U);
}

Sensor_Status_t MAX_WakeUp(MAX3010X_Handle_t *dev) {
    if (dev == NULL) return SENSOR_ERR_PARAM;
    uint8_t reg = (dev->config.variant == MAX_VARIANT_30102) ? MAX_REG_MODE_CFG_30102 : MAX_REG_MODE_CFG_30100;
    uint8_t val = 0U;
    Sensor_Status_t st = max_read_regs(dev, reg, &val, 1U);
    return (st != SENSOR_OK) ? st : max_write_reg(dev, reg, (uint8_t)(val & ~0x80U));
}

Sensor_Status_t MAX_ClearFIFO(MAX3010X_Handle_t *dev) {
    if (dev == NULL) return SENSOR_ERR_PARAM;
    uint8_t zeros[3] = {0U, 0U, 0U};
    uint8_t start_reg = (dev->config.variant == MAX_VARIANT_30102) ? MAX_REG_FIFO_WR_PTR_30102 : MAX_REG_FIFO_WR_PTR_30100;
    Sensor_Status_t st = drv_to_sensor_status(I2C_MemWrite_Blocking(dev->bus, dev->dev_addr, start_reg, zeros, 3U));
    if (st != SENSOR_OK) return st;
    dev->ring_head = 0U;
    dev->ring_tail = 0U;
    dev->fifo_clear_pending = false;
    return SENSOR_OK;
}

Sensor_Status_t MAX_GetAvailableSamples(MAX3010X_Handle_t *dev, uint8_t *count) {
    if (dev == NULL || count == NULL) return SENSOR_ERR_PARAM;
    *count = 0U;
    if (dev->fifo_clear_pending) {
        const Sensor_Status_t st = MAX_ClearFIFO(dev);
        return st == SENSOR_OK ? SENSOR_ERR_NOT_READY : st;
    }
    const bool is30102 = dev->config.variant == MAX_VARIANT_30102;
    uint8_t ptrs[3] = {0U};
    const uint8_t start_reg = is30102 ? MAX_REG_FIFO_WR_PTR_30102 : MAX_REG_FIFO_WR_PTR_30100;
    Sensor_Status_t st = max_read_regs(dev, start_reg, ptrs, 3U);
    if (st != SENSOR_OK) return st;
    const uint8_t mask = is30102 ? 0x1FU : 0x0FU;
    if ((ptrs[1] & mask) != 0U) {
        ++dev->fifo_overflows;
        /* Popping a complete sample releases the full FIFO and resets its loss counter. */
        uint8_t discarded[6];
        const uint8_t data_reg = is30102 ? MAX_REG_FIFO_DATA_30102 : MAX_REG_FIFO_DATA_30100;
        st = max_read_regs(dev, data_reg, discarded, max_bytes_per_sample(dev));
        if (st != SENSOR_OK) return st;
        /* Drop the remaining backlog so the pulse filter can restart with fresh samples. */
        dev->fifo_clear_pending = true;
        st = MAX_ClearFIFO(dev);
        return st == SENSOR_OK ? SENSOR_ERR_NOT_READY : st;
    }
    *count = (uint8_t)((ptrs[0] - ptrs[2]) & mask);
    return SENSOR_OK;
}

static void max_unpack_sample(const MAX3010X_Handle_t *dev, const uint8_t *raw, MAX3010X_Sample_t *out, uint32_t ts) {
    out->timestamp_ms = ts;
    out->valid = true;
    if (dev->config.variant == MAX_VARIANT_30100) {
        out->ir  = (uint32_t)((uint16_t)raw[0] << 8 | raw[1]);
        out->red = (uint32_t)((uint16_t)raw[2] << 8 | raw[3]);
    } else if (dev->config.mode == MAX_MODE_HR_ONLY) {
        out->red = (((uint32_t)raw[0] << 16) | ((uint32_t)raw[1] << 8) | raw[2]) & 0x03FFFFU;
        out->ir  = out->red;
    } else {
        out->red = (((uint32_t)raw[0] << 16) | ((uint32_t)raw[1] << 8) | raw[2]) & 0x03FFFFU;
        out->ir  = (((uint32_t)raw[3] << 16) | ((uint32_t)raw[4] << 8) | raw[5]) & 0x03FFFFU;
    }
}

Sensor_Status_t MAX_ReadFIFOSample_Blocking(MAX3010X_Handle_t *dev, MAX3010X_Sample_t *sample) {
    if (dev == NULL || sample == NULL) return SENSOR_ERR_PARAM;

    /* FIX: the original read the FIFO data register unconditionally. Reading an empty FIFO still advances
     * the read pointer and returns stale/garbage data, so only read when a sample is really available. */
    uint8_t avail = 0U;
    Sensor_Status_t ast = MAX_GetAvailableSamples(dev, &avail);
    if (ast != SENSOR_OK) return ast;
    if (avail == 0U) return SENSOR_ERR_NOT_READY;

    uint8_t bps = max_bytes_per_sample(dev);
    uint8_t raw[6] = {0U};
    uint8_t data_reg = (dev->config.variant == MAX_VARIANT_30102) ? MAX_REG_FIFO_DATA_30102 : MAX_REG_FIFO_DATA_30100;
    Sensor_Status_t st = max_read_regs(dev, data_reg, raw, bps);
    if (st != SENSOR_OK) return st;
    max_unpack_sample(dev, raw, sample, GetTick_ms());
    (void)MAX_CheckFingerContact(dev, sample->ir);
    return SENSOR_OK;
}

Sensor_Status_t MAX_ReadLatestSample_Blocking(MAX3010X_Handle_t *dev, MAX3010X_Sample_t *sample) {
    if (dev == NULL || sample == NULL) return SENSOR_ERR_PARAM;

    const bool is30102 = (dev->config.variant == MAX_VARIANT_30102);
    const uint8_t wr_reg = is30102 ? MAX_REG_FIFO_WR_PTR_30102 : MAX_REG_FIFO_WR_PTR_30100;
    const uint8_t rd_reg = is30102 ? MAX_REG_FIFO_RD_PTR_30102 : MAX_REG_FIFO_RD_PTR_30100;
    const uint8_t mask   = is30102 ? 0x1FU : 0x0FU;

    uint8_t ptrs[3] = {0U, 0U, 0U};                       /* WR_PTR, OVF_COUNTER, RD_PTR */
    Sensor_Status_t st = max_read_regs(dev, wr_reg, ptrs, 3U);
    if (st != SENSOR_OK) return st;

    uint8_t wr = (uint8_t)(ptrs[0] & mask);
    uint8_t rd = (uint8_t)(ptrs[2] & mask);
    if (wr == rd && ptrs[1] == 0U) return SENSOR_ERR_NOT_READY;   /* empty */

    /* Point the read pointer at the newest sample (WR_PTR - 1) so slow polling never reads a stale backlog */
    uint8_t newest = (uint8_t)((wr - 1U) & mask);
    st = max_write_reg(dev, rd_reg, newest);
    if (st != SENSOR_OK) return st;

    uint8_t bps = max_bytes_per_sample(dev);
    uint8_t raw[6] = {0U};
    uint8_t data_reg = is30102 ? MAX_REG_FIFO_DATA_30102 : MAX_REG_FIFO_DATA_30100;
    st = max_read_regs(dev, data_reg, raw, bps);
    if (st != SENSOR_OK) return st;
    max_unpack_sample(dev, raw, sample, GetTick_ms());
    (void)MAX_CheckFingerContact(dev, sample->ir);
    return SENSOR_OK;
}

Sensor_Status_t MAX_ReadFIFOBurst_DMA_Start(MAX3010X_Handle_t *dev, DMA_Stream_TypeDef *dma_rx_stream,
                                            uint32_t dma_channel, uint8_t num_samples) {
    if (dev == NULL || dma_rx_stream == NULL || num_samples == 0U) return SENSOR_ERR_PARAM;
    if (dev->dma_busy) return SENSOR_BUSY;

    uint8_t bps = max_bytes_per_sample(dev);
    uint16_t total_bytes = (uint16_t)num_samples * (uint16_t)bps;
    if (total_bytes > MAX3010X_DMA_BUF_LEN) {
        num_samples = (uint8_t)(MAX3010X_DMA_BUF_LEN / bps);
        total_bytes = (uint16_t)num_samples * (uint16_t)bps;
    }
    dev->dma_num_samples = num_samples;
    dev->dma_busy        = true;
    uint8_t data_reg     = (dev->config.variant == MAX_VARIANT_30102) ? MAX_REG_FIFO_DATA_30102 : MAX_REG_FIFO_DATA_30100;

    Drv_Status_t st = I2C_MemRead_DMA_Start(dev->bus, dma_rx_stream, dma_channel,
                                            dev->dev_addr, data_reg, dev->dma_buf, total_bytes);
    if (st != DRV_OK) {
        dev->dma_busy = false;
        return drv_to_sensor_status(st);
    }
    return SENSOR_OK;
}

void MAX_DMA_RxCpltCallback(MAX3010X_Handle_t *dev, uint32_t timestamp_ms) {
    if (dev == NULL) return;
    I2C_DMA_RxComplete(dev->bus);
    uint8_t bps = max_bytes_per_sample(dev);
    for (uint8_t i = 0U; i < dev->dma_num_samples; i++) {
        MAX3010X_Sample_t s;
        max_unpack_sample(dev, &dev->dma_buf[i * bps], &s, timestamp_ms);
        (void)MAX_CheckFingerContact(dev, s.ir);
        max_push_sample(dev, &s);
    }
    dev->dma_busy   = false;
    dev->data_ready = true;
}

bool MAX_PopSample(MAX3010X_Handle_t *dev, MAX3010X_Sample_t *out_sample) {
    if (dev == NULL || out_sample == NULL || dev->ring_head == dev->ring_tail) return false;
    *out_sample    = dev->ring_buf[dev->ring_tail];
    dev->ring_tail = (uint8_t)((dev->ring_tail + 1U) % MAX3010X_RING_BUF_SIZE);
    if (dev->ring_head == dev->ring_tail) dev->data_ready = false;
    return true;
}

Sensor_Status_t MAX_ReadInterruptStatus(MAX3010X_Handle_t *dev, uint16_t *status_flags) {
    if (dev == NULL || status_flags == NULL) return SENSOR_ERR_PARAM;
    uint8_t buf[2] = {0U, 0U};
    uint16_t len = (dev->config.variant == MAX_VARIANT_30102) ? 2U : 1U;
    Sensor_Status_t st = max_read_regs(dev, MAX_REG_INT_STATUS_1, buf, len);
    if (st != SENSOR_OK) return st;
    *status_flags = (uint16_t)((uint16_t)buf[1] << 8 | buf[0]);
    return SENSOR_OK;
}

Sensor_Status_t MAX_ReadDieTemp(MAX3010X_Handle_t *dev, float *temp_c) {
    if (dev == NULL || temp_c == NULL || dev->config.variant != MAX_VARIANT_30102) return SENSOR_ERR_PARAM;
    Sensor_Status_t st = max_write_reg(dev, MAX_REG_TEMP_CFG_30102, 0x01U);
    if (st != SENSOR_OK) return st;
    Delay_ms(35U);
    uint8_t buf[2] = {0U, 0U};
    st = max_read_regs(dev, MAX_REG_TEMP_INT_30102, buf, 2U);
    if (st != SENSOR_OK) return st;
    *temp_c = (float)((int8_t)buf[0]) + ((float)(buf[1] & 0x0FU) * 0.0625f);
    return SENSOR_OK;
}

bool MAX_CheckFingerContact(MAX3010X_Handle_t *dev, uint32_t ir_sample) {
    if (dev == NULL) return false;
    dev->finger_detected = (ir_sample >= dev->contact_ir_thresh);
    return dev->finger_detected;
}

float MAX_GetSignalQuality(const MAX3010X_Handle_t *dev) {
    if (dev == NULL || !dev->finger_detected) return 0.0f;
    uint8_t last_idx = (uint8_t)((dev->ring_head + MAX3010X_RING_BUF_SIZE - 1U) % MAX3010X_RING_BUF_SIZE);
    uint32_t ir = dev->ring_buf[last_idx].ir;
    uint32_t max_adc = (dev->config.variant == MAX_VARIANT_30102) ? 262143U : 65535U;
    if (ir > (max_adc * 95U) / 100U) return 0.2f;
    if (ir < dev->contact_ir_thresh) return 0.0f;
    return 1.0f;
}

Sensor_Status_t MAX_ReadFIFOBatch(MAX3010X_Handle_t *dev, PPG_Data_t *samples,
                                 uint8_t capacity, uint8_t *count) {
    if (dev == NULL || samples == NULL || count == NULL || capacity == 0U || capacity > 4U)
        return SENSOR_ERR_PARAM;
    *count = 0U;
    uint8_t available;
    Sensor_Status_t st = MAX_GetAvailableSamples(dev, &available);
    if (st != SENSOR_OK) return st;
    if (available == 0U) return SENSOR_ERR_NOT_READY;
    if (available > capacity) available = capacity;
    const uint8_t bps = max_bytes_per_sample(dev);
    const uint8_t reg = dev->config.variant == MAX_VARIANT_30102 ? MAX_REG_FIFO_DATA_30102 : MAX_REG_FIFO_DATA_30100;
    uint8_t raw[4U * 6U];
    st = max_read_regs(dev, reg, raw, available * bps);
    if (st != SENSOR_OK) return st;
    for (uint8_t i = 0U; i < available; ++i) max_unpack_sample(dev, &raw[i*bps], &samples[i], 0U);
    *count = available;
    return SENSOR_OK;
}
