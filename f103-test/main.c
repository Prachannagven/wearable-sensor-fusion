
#include "stm32f10x.h"

static void delay(volatile uint32_t count)
{
    while (count--)
    {
        __NOP();
    }
}

int main(void)
{
    // Enable clock for GPIOA (IOPAEN = bit 2)
    RCC->APB2ENR |= (1U << 2);

    // PA5 configuration is in GPIOA_CRL, bits 23:20.
    // Clear CNF5[1:0] and MODE5[1:0].
    GPIOA->CRL &= ~(0xFU << 20);

    // MODE5 = 10: Output at 2 MHz
    // CNF5  = 00: General-purpose push-pull
    GPIOA->CRL |= (0x2U << 20);

    while (1)
    {
        // Turn LD2 on: Set PA5
        GPIOA->BSRR = (1U << 5);
        delay(1000000U);

        // Turn LD2 off: Reset PA5
        GPIOA->BSRR = (1U << 21);
        delay(1000000U);
    }
}
