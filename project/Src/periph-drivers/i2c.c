#include "periph-drivers/i2c.h"
#include "periph-drivers/gpio.h"

/* ============================================================================
 * Pin map (STM32F407): I2C2 = PB10 (SCL) / PB11 (SDA), I2C3 = PA8 (SCL) / PC9 (SDA), AF4
 * ========================================================================== */
typedef struct {
    GPIO_TypeDef *scl_port;
    uint16_t      scl_pin;
    GPIO_TypeDef *sda_port;
    uint16_t      sda_pin;
} i2c_pins_t;

static bool i2c_get_pins(I2C_TypeDef *i2c, i2c_pins_t *p) {
    if (i2c == I2C2) {
        p->scl_port = GPIOB; p->scl_pin = (1U << 10);
        p->sda_port = GPIOB; p->sda_pin = (1U << 11);
        return true;
    }
    if (i2c == I2C3) {
        p->scl_port = GPIOA; p->scl_pin = (1U << 8);
        p->sda_port = GPIOC; p->sda_pin = (1U << 9);
        return true;
    }
    return false;
}

static void i2c_enable_clock(I2C_TypeDef *i2c) {
    if (i2c == I2C2)      RCC->APB1ENR |= RCC_APB1ENR_I2C2EN;
    else if (i2c == I2C3) RCC->APB1ENR |= RCC_APB1ENR_I2C3EN;
    (void)RCC->APB1ENR; /* read-back: guarantees the clock is running before first register access */
}

static void i2c_configure_pins_af(I2C_TypeDef *i2c) {
    i2c_pins_t p;
    if (!i2c_get_pins(i2c, &p)) return;
    /* Open-Drain + Pull-up, AF4 (unchanged from original) */
    GPIO_PinCfg_t scl = {p.scl_port, p.scl_pin, GPIO_MODE_AF, GPIO_OTYPE_OD, GPIO_SPEED_FAST, GPIO_PULLUP, 4U, GPIO_EXTI_NONE};
    GPIO_PinCfg_t sda = {p.sda_port, p.sda_pin, GPIO_MODE_AF, GPIO_OTYPE_OD, GPIO_SPEED_FAST, GPIO_PULLUP, 4U, GPIO_EXTI_NONE};
    (void)GPIO_InitPin(&scl);
    (void)GPIO_InitPin(&sda);
}


/* I2C "bus clear": if a slave was left mid-byte (typical after a debugger/MCU reset) it can hold SDA low
 * forever and the peripheral will report BUSY. Clock SCL up to 9 times until SDA is released, then issue a STOP.
 * Leaves both pins as open-drain GPIO outputs released high. Must be called with PE = 0. */
static void i2c_bus_clear(I2C_TypeDef *i2c) {
    i2c_pins_t p;
    if (!i2c_get_pins(i2c, &p)) return;

    GPIO_EnablePortClock(p.scl_port);
    GPIO_EnablePortClock(p.sda_port);
    /* Pre-load ODR high BEFORE switching to output, so the line is never pulled low by the mode change */
    GPIO_WritePin(p.scl_port, p.scl_pin, GPIO_PIN_SET);
    GPIO_WritePin(p.sda_port, p.sda_pin, GPIO_PIN_SET);

    GPIO_PinCfg_t scl = {p.scl_port, p.scl_pin, GPIO_MODE_OUTPUT, GPIO_OTYPE_OD, GPIO_SPEED_FAST, GPIO_PULLUP, 0U, GPIO_EXTI_NONE};
    GPIO_PinCfg_t sda = {p.sda_port, p.sda_pin, GPIO_MODE_OUTPUT, GPIO_OTYPE_OD, GPIO_SPEED_FAST, GPIO_PULLUP, 0U, GPIO_EXTI_NONE};
    (void)GPIO_InitPin(&scl);
    (void)GPIO_InitPin(&sda);
    Delay_us(10U);

    for (uint8_t n = 0U; n < 9U && GPIO_ReadPin(p.sda_port, p.sda_pin) == GPIO_PIN_RESET; n++) {
        GPIO_WritePin(p.scl_port, p.scl_pin, GPIO_PIN_RESET);
        Delay_us(5U);
        GPIO_WritePin(p.scl_port, p.scl_pin, GPIO_PIN_SET);
        Delay_us(5U);
    }

    /* Manual STOP: SDA low -> SCL high -> SDA high */
    GPIO_WritePin(p.sda_port, p.sda_pin, GPIO_PIN_RESET);
    Delay_us(5U);
    GPIO_WritePin(p.scl_port, p.scl_pin, GPIO_PIN_SET);
    Delay_us(5U);
    GPIO_WritePin(p.sda_port, p.sda_pin, GPIO_PIN_SET);
    Delay_us(5U);
}

/* Derive bus timing from the live APB clock, including HSI fallback. */
static void i2c_apply_timing(const I2C_Bus_t *bus) {
    I2C_TypeDef *i2c = bus->instance;

    const uint32_t pclk_hz = RCC_APB1Hz();
    const uint32_t pclk1_mhz = pclk_hz / 1000000U;
    i2c->CR2 = pclk1_mhz;

    if (bus->clock_hz > 100000U) {
        /* Fast mode (400 kHz), duty cycle Tlow/Thigh = 2 (DUTY = 0): CCR = PCLK1 / (3 * f_scl) */
        uint32_t ccr = (pclk_hz + 3U * bus->clock_hz - 1U) / (3U * bus->clock_hz);
        if (ccr < 1U) ccr = 1U;
        i2c->CCR = I2C_CCR_FS | (ccr & I2C_CCR_CCR);
        i2c->TRISE = ((pclk1_mhz * 300U) / 1000U) + 1U; /* Max 300 ns rise time in FM */
    } else {
        /* Standard mode (100 kHz): CCR = PCLK1 / (2 * f_scl) */
        uint32_t ccr = (pclk_hz + 2U * bus->clock_hz - 1U) / (2U * bus->clock_hz);
        if (ccr < 4U) ccr = 4U;
        i2c->CCR = (ccr & I2C_CCR_CCR);
        i2c->TRISE = pclk1_mhz + 1U; /* Max 1000 ns rise time in SM */
    }
}

/* Full hardware (re)initialisation: shared by I2C_Bus_Init() and I2C_Bus_Recover(). */
static void i2c_hw_init(I2C_Bus_t *bus) {
    I2C_TypeDef *i2c = bus->instance;

    i2c_enable_clock(i2c);
    i2c->CR1 &= ~I2C_CR1_PE;
    i2c_bus_clear(i2c);              /* pins are GPIO-high here, as required for a safe SWRST (F4 erratum) */
    i2c->CR1 |= I2C_CR1_SWRST;
    i2c->CR1 &= ~I2C_CR1_SWRST;
    i2c_configure_pins_af(i2c);
    i2c_apply_timing(bus);
    i2c->CR1 |= I2C_CR1_PE;
}

/* ============================================================================
 * Low-level helpers
 * ========================================================================== */

static Drv_Status_t i2c_wait_sr1_flag(I2C_Bus_t *bus, uint32_t flag, uint32_t timeout_ms) {
    I2C_TypeDef *i2c = bus->instance;
    uint32_t start = GetTick_ms();
    while ((i2c->SR1 & flag) == 0U) {
        uint32_t sr1 = i2c->SR1;
        if (sr1 & (I2C_SR1_AF | I2C_SR1_BERR | I2C_SR1_ARLO | I2C_SR1_OVR)) {
            bus->err_sr1  = sr1;          /* diagnostics: what went wrong, and while waiting for what */
            bus->err_wait = flag;
            (void)i2c->SR2;
            i2c->SR1 &= ~(I2C_SR1_AF | I2C_SR1_BERR | I2C_SR1_ARLO | I2C_SR1_OVR);
            return DRV_ERR;
        }
        if ((GetTick_ms() - start) > timeout_ms) {
            bus->err_sr1  = sr1;
            bus->err_wait = flag | 0x80000000U;
            return DRV_TIMEOUT;
        }
    }
    return DRV_OK;
}

/* Every error exit after START has been issued goes through here, so the bus is ALWAYS released.
 * (The original driver returned without STOP on several paths, leaving BUSY set forever and
 *  making every later transfer on that bus time out.) */
static Drv_Status_t i2c_abort(I2C_Bus_t *bus, Drv_Status_t st) {
    I2C_TypeDef *i2c = bus->instance;
    i2c->CR1 |= I2C_CR1_STOP;
    i2c->SR1 &= ~(I2C_SR1_AF | I2C_SR1_BERR | I2C_SR1_ARLO | I2C_SR1_OVR);
    i2c->CR1 &= ~I2C_CR1_POS;
    i2c->CR1 |= I2C_CR1_ACK;
    if (st == DRV_TIMEOUT) {
        I2C_Bus_Recover(bus);        /* peripheral/slave is wedged: full bus clear + re-init */
    }
    return st;
}

static Drv_Status_t i2c_wait_not_busy(I2C_Bus_t *bus) {
    I2C_TypeDef *i2c = bus->instance;
    uint32_t start = GetTick_ms();
    while ((i2c->SR2 & I2C_SR2_BUSY) != 0U) {
        if ((GetTick_ms() - start) > bus->timeout_ms) {
            I2C_Bus_Recover(bus);
            /* After recovery the bus should be free; if not, report the timeout */
            return ((i2c->SR2 & I2C_SR2_BUSY) != 0U) ? DRV_TIMEOUT : DRV_OK;
        }
    }
    return DRV_OK;
}

/* START + address byte (already including R/W bit) + wait for ADDR. Does NOT clear ADDR. */
static Drv_Status_t i2c_start_addr(I2C_Bus_t *bus, uint8_t addr_byte, uint32_t to) {
    I2C_TypeDef *i2c = bus->instance;
    i2c->CR1 |= I2C_CR1_START;
    Drv_Status_t st = i2c_wait_sr1_flag(bus, I2C_SR1_SB, to);
    if (st != DRV_OK) return st;
    i2c->DR = addr_byte;
    return i2c_wait_sr1_flag(bus, I2C_SR1_ADDR, to);
}

static inline void i2c_clear_addr(I2C_TypeDef *i2c) {
    (void)i2c->SR1;
    (void)i2c->SR2;
}

/* ============================================================================
 * Public API
 * ========================================================================== */

Drv_Status_t I2C_Bus_Init(I2C_Bus_t *bus, const I2C_BusCfg_t *cfg) {
    if (bus == NULL || cfg == NULL || (cfg->instance != I2C2 && cfg->instance != I2C3) ||
        cfg->clock_hz > 400000U || (cfg->clock_hz != 0U && cfg->clock_hz < 10000U)) return DRV_PARAM;

    /* Idempotent: a second init of an already-running bus (e.g. MPU and BMP280 both calling it for I2C2)
     * must not SWRST the peripheral in the middle of a session. */
    if (bus->instance == cfg->instance && (cfg->instance->CR1 & I2C_CR1_PE) != 0U) {
        return DRV_OK;
    }

    bus->instance   = cfg->instance;
    bus->clock_hz   = (cfg->clock_hz > 0U) ? cfg->clock_hz : 400000U;
    bus->timeout_ms = (cfg->timeout_ms > 0U) ? cfg->timeout_ms : 50U;
    bus->busy       = false;
    bus->err_sr1    = 0U;
    bus->err_wait   = 0U;

    i2c_hw_init(bus);
    return DRV_OK;
}

Drv_Status_t I2C_MemWrite_Blocking(I2C_Bus_t *bus, uint16_t dev_addr_8bit, uint8_t reg_addr,
                                   const uint8_t *data, uint16_t len) {
    if (bus == NULL || bus->instance == NULL || dev_addr_8bit > 0xFEU || (len != 0U && data == NULL)) return DRV_PARAM;
    if (bus->busy) return DRV_BUSY;

    I2C_TypeDef *i2c = bus->instance;
    uint32_t to = bus->timeout_ms;

    Drv_Status_t st = i2c_wait_not_busy(bus);
    if (st != DRV_OK) return st;

    st = i2c_start_addr(bus, (uint8_t)(dev_addr_8bit & ~0x01U), to);   /* transmitter address */
    if (st != DRV_OK) return i2c_abort(bus, st);
    i2c_clear_addr(i2c);

    st = i2c_wait_sr1_flag(bus, I2C_SR1_TXE, to);
    if (st != DRV_OK) return i2c_abort(bus, st);
    i2c->DR = reg_addr;

    for (uint16_t i = 0U; i < len; i++) {
        st = i2c_wait_sr1_flag(bus, I2C_SR1_TXE, to);
        if (st != DRV_OK) return i2c_abort(bus, st);
        i2c->DR = data[i];
    }

    st = i2c_wait_sr1_flag(bus, I2C_SR1_BTF, to);
    if (st != DRV_OK) return i2c_abort(bus, st);
    i2c->CR1 |= I2C_CR1_STOP;
    return DRV_OK;
}

static Drv_Status_t i2c_receive(I2C_Bus_t *bus, uint16_t dev_addr_8bit,
                               uint8_t *data, uint16_t len) {
    I2C_TypeDef *i2c = bus->instance;
    const uint32_t to = bus->timeout_ms;
    /* START or repeated START, then the receiver sequence for this length. */
    i2c->CR1 &= ~I2C_CR1_POS;
    i2c->CR1 |= I2C_CR1_ACK;
    Drv_Status_t st = i2c_start_addr(bus, (uint8_t)(dev_addr_8bit | 0x01U), to);
    if (st != DRV_OK) return i2c_abort(bus, st);

    if (len == 1U) {
        /* RM0090 N=1: NACK the only byte -> clear ACK before clearing ADDR, STOP right after */
        const uint32_t irq = __get_PRIMASK();
        __disable_irq();
        i2c->CR1 &= ~I2C_CR1_ACK;
        i2c_clear_addr(i2c);
        i2c->CR1 |= I2C_CR1_STOP;
        __set_PRIMASK(irq);
        st = i2c_wait_sr1_flag(bus, I2C_SR1_RXNE, to);
        if (st != DRV_OK) return i2c_abort(bus, st);
        data[0] = (uint8_t)i2c->DR;

    } else if (len == 2U) {
        i2c->CR1 |= I2C_CR1_POS;
        const uint32_t irq = __get_PRIMASK();
        __disable_irq();
        i2c_clear_addr(i2c);
        i2c->CR1 &= ~I2C_CR1_ACK;
        __set_PRIMASK(irq);
        st = i2c_wait_sr1_flag(bus, I2C_SR1_BTF, to);
        if (st != DRV_OK) return i2c_abort(bus, st);
        i2c->CR1 |= I2C_CR1_STOP;
        data[0] = (uint8_t)i2c->DR;
        data[1] = (uint8_t)i2c->DR;
    } else {
        /* RM0090 N>2 */
        i2c_clear_addr(i2c);
        uint16_t i = 0U;

        /* Bytes 0 .. N-4: plain RXNE reads with ACK enabled */
        while ((uint16_t)(len - i) > 3U) {
            st = i2c_wait_sr1_flag(bus, I2C_SR1_RXNE, to);
            if (st != DRV_OK) return i2c_abort(bus, st);
            data[i++] = (uint8_t)i2c->DR;
        }

        /* Three bytes left. Wait for BTF: third-from-last is in DR, second-from-last in the shift register,
         * and SCL is stretched -> it is now safe to clear ACK so the LAST byte gets NACKed. */
        st = i2c_wait_sr1_flag(bus, I2C_SR1_BTF, to);
        if (st != DRV_OK) return i2c_abort(bus, st);
        i2c->CR1 &= ~I2C_CR1_ACK;
        data[i++] = (uint8_t)i2c->DR;
        st = i2c_wait_sr1_flag(bus, I2C_SR1_BTF, to);
        if (st != DRV_OK) return i2c_abort(bus, st);
        i2c->CR1 |= I2C_CR1_STOP;
        data[i++] = (uint8_t)i2c->DR;
        data[i] = (uint8_t)i2c->DR;
    }

    /* Restore defaults for the next transfer */
    i2c->CR1 &= ~I2C_CR1_POS;
    i2c->CR1 |= I2C_CR1_ACK;
    return DRV_OK;
}

Drv_Status_t I2C_MemRead_Blocking(I2C_Bus_t *bus, uint16_t dev_addr_8bit, uint8_t reg_addr,
                                  uint8_t *data, uint16_t len) {
    if (bus == NULL || bus->instance == NULL || data == NULL || len == 0U) return DRV_PARAM;
    if (bus->busy) return DRV_BUSY;

    I2C_TypeDef *i2c = bus->instance;
    uint32_t to = bus->timeout_ms;

    Drv_Status_t st = i2c_wait_not_busy(bus);
    if (st != DRV_OK) return st;

    /* ---- Phase 1: write register pointer ---- */
    st = i2c_start_addr(bus, (uint8_t)(dev_addr_8bit & ~0x01U), to);
    if (st != DRV_OK) return i2c_abort(bus, st);
    i2c_clear_addr(i2c);

    st = i2c_wait_sr1_flag(bus, I2C_SR1_TXE, to);
    if (st != DRV_OK) return i2c_abort(bus, st);
    i2c->DR = reg_addr;

    st = i2c_wait_sr1_flag(bus, I2C_SR1_BTF, to);
    if (st != DRV_OK) return i2c_abort(bus, st);

    return i2c_receive(bus, dev_addr_8bit, data, len);
}

Drv_Status_t I2C_Read7(I2C_Bus_t *bus, uint8_t address, uint8_t *data, uint16_t len) {
    if (bus == NULL || bus->instance == NULL || address > 0x7FU || data == NULL || len == 0U)
        return DRV_PARAM;
    if (bus->busy) return DRV_BUSY;
    const Drv_Status_t status = i2c_wait_not_busy(bus);
    if (status != DRV_OK) return status;
    return i2c_receive(bus, (uint16_t)address << 1, data, len);
}

Drv_Status_t I2C_Write7(I2C_Bus_t *bus, uint8_t address, const uint8_t *data, uint16_t len) {
    if (address > 0x7FU || data == NULL || len == 0U) return DRV_PARAM;
    return I2C_MemWrite_Blocking(bus, (uint16_t)address << 1, data[0], data + 1, len - 1U);
}

Drv_Status_t I2C_MemRead7(I2C_Bus_t *bus, uint8_t address, uint8_t reg, uint8_t *data, uint16_t len) {
    if (address > 0x7FU) return DRV_PARAM;
    return I2C_MemRead_Blocking(bus, (uint16_t)address << 1, reg, data, len);
}

Drv_Status_t I2C_MemWrite7(I2C_Bus_t *bus, uint8_t address, uint8_t reg,
                          const uint8_t *data, uint16_t len) {
    if (address > 0x7FU) return DRV_PARAM;
    return I2C_MemWrite_Blocking(bus, (uint16_t)address << 1, reg, data, len);
}

Drv_Status_t I2C_MemRead_DMA_Start(I2C_Bus_t *bus, DMA_Stream_TypeDef *dma_rx_stream,
                                   uint32_t dma_channel, uint16_t dev_addr_8bit,
                                   uint8_t reg_addr, uint8_t *data, uint16_t len) {
    if (bus == NULL || bus->instance == NULL || dma_rx_stream == NULL || data == NULL || len == 0U) {
        return DRV_PARAM;
    }
    if (bus->busy) return DRV_BUSY;

    RCC->AHB1ENR |= RCC_AHB1ENR_DMA1EN;
    I2C_TypeDef *i2c = bus->instance;
    uint32_t to = bus->timeout_ms;

    Drv_Status_t st = i2c_wait_not_busy(bus);
    if (st != DRV_OK) return st;

    /* Send START + device write addr + register pointer */
    st = i2c_start_addr(bus, (uint8_t)(dev_addr_8bit & ~0x01U), to);
    if (st != DRV_OK) return i2c_abort(bus, st);
    i2c_clear_addr(i2c);

    st = i2c_wait_sr1_flag(bus, I2C_SR1_TXE, to);
    if (st != DRV_OK) return i2c_abort(bus, st);
    i2c->DR = reg_addr;
    st = i2c_wait_sr1_flag(bus, I2C_SR1_BTF, to);
    if (st != DRV_OK) return i2c_abort(bus, st);

    /* Configure DMA stream for peripheral-to-memory (unchanged) */
    dma_rx_stream->CR &= ~DMA_SxCR_EN;
    if ((dma_rx_stream->CR & DMA_SxCR_EN) != 0U) return i2c_abort(bus, DRV_BUSY);
    dma_rx_stream->PAR  = (uintptr_t)&i2c->DR;
    dma_rx_stream->M0AR = (uintptr_t)data;
    dma_rx_stream->NDTR = len;
    dma_rx_stream->CR   = ((dma_channel & 7U) << DMA_SxCR_CHSEL_Pos) |
                          DMA_SxCR_MINC | DMA_SxCR_TCIE | DMA_SxCR_PL_1;
    dma_rx_stream->CR  |= DMA_SxCR_EN;

    bus->busy = true;
    i2c->CR2 |= I2C_CR2_DMAEN | I2C_CR2_LAST;
    i2c->CR1 |= I2C_CR1_ACK | I2C_CR1_START;

    st = i2c_wait_sr1_flag(bus, I2C_SR1_SB, to);
    if (st != DRV_OK) goto dma_fail;
    i2c->DR = (uint8_t)(dev_addr_8bit | 0x01U);
    st = i2c_wait_sr1_flag(bus, I2C_SR1_ADDR, to);
    if (st != DRV_OK) goto dma_fail;
    i2c_clear_addr(i2c);
    return DRV_OK;

dma_fail:
    dma_rx_stream->CR &= ~DMA_SxCR_EN;
    i2c->CR2 &= ~(I2C_CR2_DMAEN | I2C_CR2_LAST);
    bus->busy = false;
    return i2c_abort(bus, st);
}

void I2C_DMA_RxComplete(I2C_Bus_t *bus) {
    if (bus == NULL || bus->instance == NULL) return;
    bus->instance->CR1 |= I2C_CR1_STOP;
    bus->instance->CR2 &= ~(I2C_CR2_DMAEN | I2C_CR2_LAST);
    bus->busy = false;
}

void I2C_Bus_Recover(I2C_Bus_t *bus) {
    if (bus == NULL || bus->instance == NULL) return;
    /* Original only toggled PE/SWRST, which (a) does not free a slave holding SDA low and
     * (b) left timing registers unconfigured. This does the full bus clear + re-init. */
    i2c_hw_init(bus);
    bus->busy = false;
}