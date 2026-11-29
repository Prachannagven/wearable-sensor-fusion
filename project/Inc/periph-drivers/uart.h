#ifndef UART_H
#define UART_H

#ifdef __cplusplus
extern "C" {
#endif

#include "periph-drivers/rcc.h"
#define UART_RX_CAPACITY 256U
#define UART_TX_CAPACITY 512U


typedef struct {
    USART_TypeDef *instance;    /* USART2 (GPS) or USART3 (Telemetry) */
    uint32_t       baudrate;
    uint32_t       pclk_hz;     /* MCU_APB1_HZ (42 MHz) for USART2/USART3 */
    uint32_t       timeout_ms;
} UART_PortCfg_t;

typedef struct {
    USART_TypeDef *instance;
    uint32_t       timeout_ms;
    uint8_t       *dma_rx_buf;
    uint16_t       dma_rx_size;
    volatile bool  tx_busy;
    volatile bool  idle_flag;
    uint8_t rx_ring[UART_RX_CAPACITY], tx_ring[UART_TX_CAPACITY];
    volatile uint16_t rx_read, rx_write, tx_read, tx_write;
    volatile uint32_t rx_dropped, rx_errors;
} UART_Port_t;

Drv_Status_t UART_Port_Init(UART_Port_t *u, const UART_PortCfg_t *cfg);
Drv_Status_t UART_Send_Blocking(UART_Port_t *u, const uint8_t *data, uint16_t len);
Drv_Status_t UART_SendString_Blocking(UART_Port_t *u, const char *str);
Drv_Status_t UART_Send_DMA_Start(UART_Port_t *u, DMA_Stream_TypeDef *dma_tx_stream,
                                  uint32_t dma_channel, const uint8_t *data, uint16_t len);
void         UART_DMA_TxComplete(UART_Port_t *u);
Drv_Status_t UART_StartCircularDMA_RX(UART_Port_t *u, DMA_Stream_TypeDef *dma_rx_stream,
                                      uint32_t dma_channel, uint8_t *rx_buf, uint16_t rx_size);
uint16_t     UART_GetCircularDMA_WritePos(const UART_Port_t *u, const DMA_Stream_TypeDef *dma_rx_stream);
void         UART_IRQ_IdleHandler(UART_Port_t *u);
void         UART_RecoverErrors(UART_Port_t *u);
/* Single foreground producer/consumer and one UART ISR per port. */
void UART_EnableRxIRQ(UART_Port_t *u);
void UART_ServiceIRQ(UART_Port_t *u);
bool UART_ReadByte(UART_Port_t *u, uint8_t *byte);
Drv_Status_t UART_QueueTx(UART_Port_t *u, const uint8_t *data, uint16_t len);

#ifdef __cplusplus
}
#endif

#endif /* UART_H */
