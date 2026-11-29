#include "periph-drivers/uart.h"
#include "periph-drivers/gpio.h"
#include <string.h>

static void uart_configure_pins(USART_TypeDef *usart) {
    if (usart == USART2) {
        /* PA2 = USART2_TX (AF7), PA3 = USART2_RX (AF7) */
        GPIO_PinCfg_t tx = {GPIOA, (1U << 2), GPIO_MODE_AF, GPIO_OTYPE_PP, GPIO_SPEED_FAST, GPIO_PULLUP, 7U, GPIO_EXTI_NONE};
        GPIO_PinCfg_t rx = {GPIOA, (1U << 3), GPIO_MODE_AF, GPIO_OTYPE_PP, GPIO_SPEED_FAST, GPIO_PULLUP, 7U, GPIO_EXTI_NONE};
        (void)GPIO_InitPin(&tx);
        (void)GPIO_InitPin(&rx);
        RCC->APB1ENR |= RCC_APB1ENR_USART2EN;
    } else if (usart == USART3) {
        /* PD8 = USART3_TX (AF7), PD9 = USART3_RX (AF7) */
        GPIO_PinCfg_t tx = {GPIOD, (1U << 8), GPIO_MODE_AF, GPIO_OTYPE_PP, GPIO_SPEED_FAST, GPIO_PULLUP, 7U, GPIO_EXTI_NONE};
        GPIO_PinCfg_t rx = {GPIOD, (1U << 9), GPIO_MODE_AF, GPIO_OTYPE_PP, GPIO_SPEED_FAST, GPIO_PULLUP, 7U, GPIO_EXTI_NONE};
        (void)GPIO_InitPin(&tx);
        (void)GPIO_InitPin(&rx);
        RCC->APB1ENR |= RCC_APB1ENR_USART3EN;
    }
}

Drv_Status_t UART_Port_Init(UART_Port_t *u, const UART_PortCfg_t *cfg) {
    if (u == NULL || cfg == NULL || (cfg->instance != USART2 && cfg->instance != USART3) || cfg->baudrate == 0U) return DRV_PARAM;

    memset(u, 0, sizeof(UART_Port_t));
    u->instance   = cfg->instance;
    u->timeout_ms = (cfg->timeout_ms > 0U) ? cfg->timeout_ms : 100U;

    uart_configure_pins(u->instance);

    (void)RCC->APB1ENR;
    USART_TypeDef *usart = u->instance;
    usart->CR1 = 0U;

    /* BRR = (pclk_hz + baudrate / 2) / baudrate for 16x oversampling */
    uint32_t pclk = (cfg->pclk_hz > 0U) ? cfg->pclk_hz : RCC_APB1Hz();
    usart->BRR = (pclk + (cfg->baudrate / 2U)) / cfg->baudrate;

    usart->CR1 = USART_CR1_TE | USART_CR1_RE | USART_CR1_UE;
    return DRV_OK;
}

Drv_Status_t UART_Send_Blocking(UART_Port_t *u, const uint8_t *data, uint16_t len) {
    if (u == NULL || u->instance == NULL || data == NULL || len == 0U) return DRV_PARAM;
    USART_TypeDef *usart = u->instance;
    uint32_t start = GetTick_ms();

    for (uint16_t i = 0U; i < len; i++) {
        while ((usart->SR & USART_SR_TXE) == 0U) {
            if ((GetTick_ms() - start) > u->timeout_ms) return DRV_TIMEOUT;
        }
        usart->DR = data[i];
    }

    while ((usart->SR & USART_SR_TC) == 0U) {
        if ((GetTick_ms() - start) > u->timeout_ms) return DRV_TIMEOUT;
    }
    return DRV_OK;
}

Drv_Status_t UART_SendString_Blocking(UART_Port_t *u, const char *str) {
    if (str == NULL) return DRV_PARAM;
    return UART_Send_Blocking(u, (const uint8_t *)str, (uint16_t)strlen(str));
}

Drv_Status_t UART_Send_DMA_Start(UART_Port_t *u, DMA_Stream_TypeDef *dma_tx_stream,
                                  uint32_t dma_channel, const uint8_t *data, uint16_t len) {
    if (u == NULL || u->instance == NULL || dma_tx_stream == NULL || data == NULL || len == 0U) {
        return DRV_PARAM;
    }
    if (u->tx_busy) return DRV_BUSY;

    RCC->AHB1ENR |= RCC_AHB1ENR_DMA1EN;
    dma_tx_stream->CR &= ~DMA_SxCR_EN;
    if ((dma_tx_stream->CR & DMA_SxCR_EN) != 0U) return DRV_BUSY;

    dma_tx_stream->PAR  = (uintptr_t)&u->instance->DR;
    dma_tx_stream->M0AR = (uintptr_t)data;
    dma_tx_stream->NDTR = len;
    dma_tx_stream->CR   = ((dma_channel & 7U) << DMA_SxCR_CHSEL_Pos) |
                          DMA_SxCR_MINC | DMA_SxCR_DIR_0 | DMA_SxCR_TCIE | DMA_SxCR_PL_0;

    u->tx_busy = true;
    u->instance->CR3 |= USART_CR3_DMAT;
    dma_tx_stream->CR  |= DMA_SxCR_EN;
    return DRV_OK;
}

void UART_DMA_TxComplete(UART_Port_t *u) {
    if (u == NULL || u->instance == NULL) return;
    u->instance->CR3 &= ~USART_CR3_DMAT;
    u->tx_busy = false;
}

Drv_Status_t UART_StartCircularDMA_RX(UART_Port_t *u, DMA_Stream_TypeDef *dma_rx_stream,
                                      uint32_t dma_channel, uint8_t *rx_buf, uint16_t rx_size) {
    if (u == NULL || u->instance == NULL || dma_rx_stream == NULL || rx_buf == NULL || rx_size == 0U) {
        return DRV_PARAM;
    }

    RCC->AHB1ENR |= RCC_AHB1ENR_DMA1EN;
    dma_rx_stream->CR &= ~DMA_SxCR_EN;
    if ((dma_rx_stream->CR & DMA_SxCR_EN) != 0U) return DRV_BUSY;

    u->dma_rx_buf  = rx_buf;
    u->dma_rx_size = rx_size;

    dma_rx_stream->PAR  = (uintptr_t)&u->instance->DR;
    dma_rx_stream->M0AR = (uintptr_t)rx_buf;
    dma_rx_stream->NDTR = rx_size;
    dma_rx_stream->CR   = ((dma_channel & 7U) << DMA_SxCR_CHSEL_Pos) |
                          DMA_SxCR_MINC | DMA_SxCR_CIRC | DMA_SxCR_PL_0;

    u->instance->CR3 |= USART_CR3_DMAR;
    u->instance->CR1 |= USART_CR1_IDLEIE;
    dma_rx_stream->CR  |= DMA_SxCR_EN;
    return DRV_OK;
}

uint16_t UART_GetCircularDMA_WritePos(const UART_Port_t *u, const DMA_Stream_TypeDef *dma_rx_stream) {
    if (u == NULL || dma_rx_stream == NULL || u->dma_rx_size == 0U) return 0U;
    uint16_t rem = (uint16_t)(dma_rx_stream->NDTR & 0xFFFFU);
    return (uint16_t)((u->dma_rx_size - rem) % u->dma_rx_size);
}

void UART_IRQ_IdleHandler(UART_Port_t *u) {
    if (u == NULL || u->instance == NULL) return;
    if ((u->instance->SR & USART_SR_IDLE) != 0U) {
        (void)u->instance->SR;
        (void)u->instance->DR; /* Clear IDLE flag per STM32F4 reference manual */
        u->idle_flag = true;
    }
}

void UART_RecoverErrors(UART_Port_t *u) {
    if (u == NULL || u->instance == NULL) return;
    if ((u->instance->SR & (USART_SR_ORE | USART_SR_FE | USART_SR_NE)) != 0U) {
        (void)u->instance->SR;
        (void)u->instance->DR;
    }
}

void UART_EnableRxIRQ(UART_Port_t *u) {
    u->instance->CR1 |= USART_CR1_RXNEIE;
}

void UART_ServiceIRQ(UART_Port_t *u) {
    USART_TypeDef *const s = u->instance;
    const uint32_t status = s->SR;
    const uint32_t errors = status & (USART_SR_ORE | USART_SR_FE | USART_SR_NE | USART_SR_PE);
    if ((status & USART_SR_RXNE) != 0U || errors != 0U) {
        const uint8_t value = (uint8_t)s->DR;
        const uint16_t next = (u->rx_write + 1U) % UART_RX_CAPACITY;
        if (errors != 0U) ++u->rx_errors;
        else if (next == u->rx_read) ++u->rx_dropped;
        else {
            u->rx_ring[u->rx_write] = value;
            __DMB();
            u->rx_write = next;
        }
    }
    if ((s->CR1 & USART_CR1_TXEIE) != 0U && (status & USART_SR_TXE) != 0U) {
        if (u->tx_read == u->tx_write) s->CR1 &= ~USART_CR1_TXEIE;
        else {
            s->DR = u->tx_ring[u->tx_read];
            u->tx_read = (u->tx_read + 1U) % UART_TX_CAPACITY;
        }
    }
}

bool UART_ReadByte(UART_Port_t *u, uint8_t *byte) {
    if (u->rx_read == u->rx_write) return false;
    __DMB();
    *byte = u->rx_ring[u->rx_read];
    __DMB();
    u->rx_read = (u->rx_read + 1U) % UART_RX_CAPACITY;
    return true;
}

Drv_Status_t UART_QueueTx(UART_Port_t *u, const uint8_t *data, uint16_t len) {
    if (u == NULL || u->instance == NULL || data == NULL || len == 0U ||
        len >= UART_TX_CAPACITY) return DRV_PARAM;
    uint16_t pos = u->tx_write;
    const unsigned space = (u->tx_read + UART_TX_CAPACITY - pos - 1U) % UART_TX_CAPACITY;
    if (u->tx_busy || len > space) return DRV_BUSY;
    for (uint16_t i = 0; i < len; ++i) {
        u->tx_ring[pos] = data[i];
        pos = (pos + 1U) % UART_TX_CAPACITY;
    }
    __DMB();
    const uint32_t irq = __get_PRIMASK();
    __disable_irq();
    u->tx_write = pos;
    u->instance->CR1 |= USART_CR1_TXEIE;
    __set_PRIMASK(irq);
    return DRV_OK;
}
