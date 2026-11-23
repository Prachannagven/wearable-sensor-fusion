#include "periph-drivers/spi.h"
#include "periph-drivers/gpio.h"

Drv_Status_t SPI_Bus_Init(SPI_Bus_t *spi, const SPI_BusCfg_t *cfg) {
    if (spi == NULL || cfg == NULL || cfg->instance == NULL) return DRV_PARAM;

    spi->instance   = cfg->instance;
    spi->timeout_ms = (cfg->timeout_ms > 0U) ? cfg->timeout_ms : 50U;
    spi->busy       = false;

    if (cfg->instance == SPI2) {
        /* PB13 = SPI2_SCK (AF5), PB15 = SPI2_MOSI (AF5) */
        GPIO_PinCfg_t sck  = {GPIOB, (1U << 13), GPIO_MODE_AF, GPIO_OTYPE_PP, GPIO_SPEED_HIGH, GPIO_NOPULL, 5U, GPIO_EXTI_NONE};
        GPIO_PinCfg_t mosi = {GPIOB, (1U << 15), GPIO_MODE_AF, GPIO_OTYPE_PP, GPIO_SPEED_HIGH, GPIO_NOPULL, 5U, GPIO_EXTI_NONE};
        (void)GPIO_InitPin(&sck);
        (void)GPIO_InitPin(&mosi);
        RCC->APB1ENR |= RCC_APB1ENR_SPI2EN;
    }

    SPI_TypeDef *s = cfg->instance;
    s->CR1 = 0U;
    s->CR1 = SPI_CR1_MSTR | SPI_CR1_SSM | SPI_CR1_SSI | (cfg->prescaler & SPI_CR1_BR_Msk);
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

Drv_Status_t SPI_Transmit_DMA_Start(SPI_Bus_t *spi, DMA_Stream_TypeDef *dma_tx_stream,
                                    uint32_t dma_channel, const uint8_t *tx_data, uint16_t len) {
    if (spi == NULL || spi->instance == NULL || dma_tx_stream == NULL || tx_data == NULL || len == 0U) {
        return DRV_PARAM;
    }
    if (spi->busy) return DRV_BUSY;

    RCC->AHB1ENR |= RCC_AHB1ENR_DMA1EN;
    dma_tx_stream->CR &= ~DMA_SxCR_EN;
    while ((dma_tx_stream->CR & DMA_SxCR_EN) != 0U) {}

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
    while ((spi->instance->SR & SPI_SR_BSY) != 0U) {}
    spi->instance->CR2 &= ~SPI_CR2_TXDMAEN;
    spi->busy = false;
}
