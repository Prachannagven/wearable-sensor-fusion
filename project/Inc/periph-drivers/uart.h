#ifndef PERIPH_UART_H
#define PERIPH_UART_H
#include "periph-drivers/bus_status.h"
#include "board_config.h"
#include <stdbool.h>
#include <stddef.h>
#define UART_RING_SIZE 256u
typedef struct {
    USART_TypeDef *regs;
    uint8_t tx[UART_RING_SIZE], rx[UART_RING_SIZE];
    volatile uint8_t tx_head, tx_tail, rx_head, rx_tail;
    volatile uint32_t rx_lost, errors;
    uint32_t tx_lost;
} Uart;
BusStatus uart_init(Uart *uart, USART_TypeDef *regs, uint32_t pclk, uint32_t baud);
/* Queues the complete record or returns false if insufficient space. */
bool uart_write(Uart *uart, const char *data, size_t len);
bool uart_read(Uart *uart, uint8_t *byte);
#endif
