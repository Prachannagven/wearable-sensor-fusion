#include "periph-drivers/uart.h"

static Uart *usart1;
static Uart *usart3;

BusStatus uart_init(Uart *uart, USART_TypeDef *regs, uint32_t pclk, uint32_t baud)
{
    if (baud == 0u || baud > pclk / 16u) return BUS_INVALID;
    uint32_t divisor = (pclk + baud / 2u) / baud;
    if (divisor > 65535u) return BUS_INVALID;
    uint32_t actual = pclk / divisor;
    uint32_t error = baud > actual ? baud - actual : actual - baud;
    if (error > baud / 40u) return BUS_INVALID;

    IRQn_Type irq;
    if (regs == USART1) {
        usart1 = uart;
        irq = USART1_IRQn;
    } else if (regs == USART3) {
        usart3 = uart;
        irq = USART3_IRQn;
    } else {
        return BUS_INVALID;
    }
    NVIC_DisableIRQ(irq);
    uart->regs = regs;
    uart->tx_head = uart->tx_tail = uart->rx_head = uart->rx_tail = 0;
    uart->rx_lost = uart->errors = uart->tx_lost = 0u;
    regs->CR1 = 0u;
    regs->CR2 = 0u;
    regs->CR3 = USART_CR3_EIE;
    regs->BRR = divisor;
    (void)regs->SR;
    (void)regs->DR;
    regs->CR1 = USART_CR1_UE | USART_CR1_TE | USART_CR1_RE | USART_CR1_RXNEIE;
    NVIC_SetPriority(irq, 2u);
    NVIC_ClearPendingIRQ(irq);
    NVIC_EnableIRQ(irq);
    return BUS_OK;
}

bool uart_write(Uart *uart, const char *data, size_t len)
{
    uint8_t head = uart->tx_head;
    size_t free_bytes = (uint8_t)(uart->tx_tail - head - 1u);
    if (!uart->regs || len > free_bytes) {
        ++uart->tx_lost;
        return false;
    }
    for (size_t i = 0; i < len; ++i) uart->tx[head++] = (uint8_t)data[i];
    uint32_t irq = __get_PRIMASK();
    __disable_irq();
    __DMB();
    uart->tx_head = head;
    uart->regs->CR1 |= USART_CR1_TXEIE;
    __set_PRIMASK(irq);
    return true;
}

bool uart_read(Uart *uart, uint8_t *byte)
{
    uint8_t tail = uart->rx_tail;
    if (tail == uart->rx_head) return false;
    __DMB();
    *byte = uart->rx[tail];
    __DMB();
    uart->rx_tail = (uint8_t)(tail + 1u);
    return true;
}

static void service(Uart *uart)
{
    const uint32_t errors = USART_SR_ORE | USART_SR_NE | USART_SR_FE | USART_SR_PE;
    USART_TypeDef *regs = uart->regs;
    uint32_t status = regs->SR;
    if (status & (errors | USART_SR_RXNE)) {
        uint8_t byte = (uint8_t)regs->DR;
        uint8_t head = uart->rx_head;
        uint8_t next = (uint8_t)(head + 1u);
        if (status & errors) {
            ++uart->errors;
            ++uart->rx_lost;
        } else if (next == uart->rx_tail) {
            ++uart->rx_lost;
        } else {
            uart->rx[head] = byte;
            __DMB();
            uart->rx_head = next;
        }
    }
    if ((status & USART_SR_TXE) && (regs->CR1 & USART_CR1_TXEIE)) {
        uint8_t tail = uart->tx_tail;
        if (tail == uart->tx_head) {
            regs->CR1 &= ~USART_CR1_TXEIE;
        } else {
            regs->DR = uart->tx[tail];
            uart->tx_tail = (uint8_t)(tail + 1u);
        }
    }
}

void USART1_IRQHandler(void)
{
    if (usart1) service(usart1);
}

void USART3_IRQHandler(void)
{
    if (usart3) service(usart3);
}
