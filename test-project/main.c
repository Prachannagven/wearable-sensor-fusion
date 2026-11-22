#include "stm32f4xx.h"

int main(void)
{
    // Enable clock for GPIOD
    RCC->AHB1ENR |= (1U << 3);

    // Configure PD12 as output
    GPIOD->MODER &= ~(3U << 24);
    GPIOD->MODER |=  (1U << 24);

    while (1)
    {
        // Toggle PD12 (green LED)
        GPIOD->ODR ^= (1U << 12);

        // Software delay
        for (volatile uint32_t i = 0; i < 500000; i++);
    }
}
