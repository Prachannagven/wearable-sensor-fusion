#include "board_config.h"
#include "periph-drivers/spi.h"
#include "periph-drivers/gpio.h"

Drv_Status_t SPI_Bus_Init(SPI_Bus_t *spi, const SPI_BusCfg_t *cfg) {
    if (spi == NULL || cfg == NULL || cfg->instance != BOARD_IMU_SPI) return DRV_PARAM;

    spi->instance   = cfg->instance;
    spi->timeout_ms = (cfg->timeout_ms > 0U) ? cfg->timeout_ms : 50U;
    spi->busy       = false;

    if (cfg->instance == BOARD_IMU_SPI) {
        GPIO_PinCfg_t sck = {BOARD_IMU_SPI_GPIO, BOARD_IMU_SPI_SCK_PIN, GPIO_MODE_AF, GPIO_OTYPE_PP,
                              GPIO_SPEED_HIGH, GPIO_NOPULL, BOARD_IMU_SPI_AF, GPIO_EXTI_NONE};
        GPIO_PinCfg_t miso = sck;
        GPIO_PinCfg_t mosi = sck;
        miso.pin = BOARD_IMU_SPI_MISO_PIN;
        mosi.pin = BOARD_IMU_SPI_MOSI_PIN;
        (void)GPIO_InitPin(&sck);
        (void)GPIO_InitPin(&miso);
        (void)GPIO_InitPin(&mosi);
        RCC->APB1ENR |= RCC_APB1ENR_SPI2EN;
        (void)RCC->APB1ENR;
    }

    SPI_TypeDef *s = cfg->instance;
    s->CR1 = 0U;
    s->CR1 = SPI_CR1_MSTR | SPI_CR1_SSM | SPI_CR1_SSI | (cfg->prescaler & SPI_CR1_BR_Msk) |
             (cfg->mode & (SPI_CR1_CPOL | SPI_CR1_CPHA));
    s->CR2 = 0U;
    s->CR1 |= SPI_CR1_SPE;
    return DRV_OK;
}

Drv_Status_t SPI_Transmit_Blocking(SPI_Bus_t *spi, const uint8_t *tx_data, uint16_t len) {
    if (spi == NULL || spi->instance == NULL || tx_data == NULL || len == 0U) return DRV_PARAM;
    if (spi->busy) return DRV_BUSY;

    SPI_TypeDef *s = spi->instance;
    uint32_t start = GetTick_ms();

    for (uint16_t i = 0U; i < len; i++) {
        while ((s->SR & SPI_SR_TXE) == 0U) {
            if ((GetTick_ms() - start) > spi->timeout_ms) return DRV_TIMEOUT;
        }
        *((volatile uint8_t *)&s->DR) = tx_data[i];
    }

    while ((s->SR & SPI_SR_TXE) == 0U || (s->SR & SPI_SR_BSY) != 0U) {
        if ((GetTick_ms() - start) > spi->timeout_ms) return DRV_TIMEOUT;
    }
    /* Clear OVR flag if RX byte accumulated */
    (void)s->DR;
    (void)s->SR;
    return DRV_OK;
}

Drv_Status_t SPI_TransferSelected_Blocking(SPI_Bus_t *spi, GPIO_TypeDef *cs_port, uint16_t cs_pin,
                                          const uint8_t *tx, uint8_t *rx, uint16_t len) {
    if (spi == NULL || spi->instance == NULL || cs_port == NULL || cs_pin == 0U ||
        (cs_pin & (cs_pin - 1U)) != 0U || tx == NULL || len == 0U) return DRV_PARAM;
    if (spi->busy) return DRV_BUSY;

    /* All transaction starts are serialized by the foreground bus owner. */
    spi->busy = true;
    SPI_TypeDef *s = spi->instance;
    uint32_t start = GetTick_ms();
    Drv_Status_t status = DRV_TIMEOUT;
    /* Discard stale RX data left by any previous transmit-only transfer. */
    (void)s->DR;
    (void)s->SR;
    GPIO_WritePin(cs_port, cs_pin, GPIO_PIN_RESET);

    for (uint16_t i = 0U; i < len; i++) {
        while ((s->SR & SPI_SR_TXE) == 0U) {
            if ((GetTick_ms() - start) >= spi->timeout_ms) goto finish;
        }
        *((volatile uint8_t *)&s->DR) = tx[i];
        while ((s->SR & SPI_SR_RXNE) == 0U) {
            if ((GetTick_ms() - start) >= spi->timeout_ms) goto finish;
        }
        uint8_t value = *((volatile uint8_t *)&s->DR);
        if (rx != NULL) rx[i] = value;
    }
    while ((s->SR & SPI_SR_TXE) == 0U || (s->SR & SPI_SR_BSY) != 0U) {
        if ((GetTick_ms() - start) >= spi->timeout_ms) goto finish;
    }
    status = DRV_OK;

finish:
    if (status != DRV_OK) {
        /* Abort an incomplete transfer and clear RX/overrun before the next transaction. */
        s->CR1 &= ~SPI_CR1_SPE;
        (void)s->DR;
        (void)s->SR;
    }
    GPIO_WritePin(cs_port, cs_pin, GPIO_PIN_SET);
    if (status != DRV_OK) s->CR1 |= SPI_CR1_SPE;
    spi->busy = false;
    return status;
}

Drv_Status_t SPI_Transmit_DMA_Start(SPI_Bus_t *spi, DMA_Stream_TypeDef *dma_tx_stream,
                                    uint32_t dma_channel, const uint8_t *tx_data, uint16_t len) {
    if (spi == NULL || spi->instance == NULL || dma_tx_stream == NULL || tx_data == NULL || len == 0U) {
        return DRV_PARAM;
    }
    if (spi->busy) return DRV_BUSY;

    RCC->AHB1ENR |= RCC_AHB1ENR_DMA1EN;
    dma_tx_stream->CR &= ~DMA_SxCR_EN;
    if ((dma_tx_stream->CR & DMA_SxCR_EN) != 0U) return DRV_BUSY;

    dma_tx_stream->PAR  = (uintptr_t)&spi->instance->DR;
    dma_tx_stream->M0AR = (uintptr_t)tx_data;
    dma_tx_stream->NDTR = len;
    dma_tx_stream->CR   = ((dma_channel & 7U) << DMA_SxCR_CHSEL_Pos) |
                          DMA_SxCR_MINC | DMA_SxCR_DIR_0 | DMA_SxCR_TCIE | DMA_SxCR_PL_1;

    spi->busy = true;
    spi->instance->CR2 |= SPI_CR2_TXDMAEN;
    dma_tx_stream->CR  |= DMA_SxCR_EN;
    return DRV_OK;
}

void SPI_DMA_TxComplete(SPI_Bus_t *spi) {
    if (spi == NULL || spi->instance == NULL) return;
    const uint32_t start = Timer_NowUs();
    while ((spi->instance->SR & SPI_SR_BSY) != 0U && Timer_NowUs() - start < 100U) {}
    spi->instance->CR2 &= ~SPI_CR2_TXDMAEN;
    spi->busy = false;
}
