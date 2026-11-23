#include "periph-drivers/rcc.h"

static volatile uint32_t g_tick_ms = 0U;

Drv_Status_t SystemClock_168MHz_Init(void) {
    /* Enable PWR clock and set VOS scale 1 for 168 MHz operation */
    RCC->APB1ENR |= RCC_APB1ENR_PWREN;
    PWR->CR |= PWR_CR_VOS;

    /* Set Flash latency to 5 wait states + Prefetch + ICEN + DCEN */
    FLASH->ACR = FLASH_ACR_LATENCY_5WS | FLASH_ACR_PRFTEN | FLASH_ACR_ICEN | FLASH_ACR_DCEN;

    /* Enable HSE (8 MHz crystal on STM32F407 Discovery) */
    RCC->CR |= RCC_CR_HSEON;
    uint32_t timeout = 500000U;
    while (((RCC->CR & RCC_CR_HSERDY) == 0U) && (--timeout > 0U)) {}
    if (timeout == 0U) return DRV_TIMEOUT;

    /* Configure PLL: HSE (8 MHz) / PLLM (8) * PLLN (336) / PLLP (2) = 168 MHz, PLLQ (7) = 48 MHz */
    RCC->PLLCFGR = (8U << RCC_PLLCFGR_PLLM_Pos) |
                   (336U << RCC_PLLCFGR_PLLN_Pos) |
                   (0U << RCC_PLLCFGR_PLLP_Pos) | /* PLLP = 2 -> (0 << 16) */
                   RCC_PLLCFGR_PLLSRC_HSE |
                   (7U << RCC_PLLCFGR_PLLQ_Pos);

    /* AHB = /1 (168 MHz), APB1 = /4 (42 MHz, max 42 MHz), APB2 = /2 (84 MHz, max 84 MHz) */
    RCC->CFGR = RCC_CFGR_HPRE_DIV1 | RCC_CFGR_PPRE1_DIV4 | RCC_CFGR_PPRE2_DIV2;

    /* Enable PLL */
    RCC->CR |= RCC_CR_PLLON;
    timeout = 500000U;
    while (((RCC->CR & RCC_CR_PLLRDY) == 0U) && (--timeout > 0U)) {}
    if (timeout == 0U) return DRV_TIMEOUT;

    /* Select PLL as system clock */
    RCC->CFGR &= ~RCC_CFGR_SW;
    RCC->CFGR |= RCC_CFGR_SW_PLL;
    timeout = 500000U;
    while (((RCC->CFGR & RCC_CFGR_SWS) != RCC_CFGR_SWS_PLL) && (--timeout > 0U)) {}
    if (timeout == 0U) return DRV_TIMEOUT;

    return DRV_OK;
}

void SysTick_1ms_Init(void) {
    SysTick->LOAD = (MCU_SYSCLK_HZ / 1000U) - 1U;
    SysTick->VAL  = 0U;
    SysTick->CTRL = SysTick_CTRL_CLKSOURCE_Msk | SysTick_CTRL_TICKINT_Msk | SysTick_CTRL_ENABLE_Msk;
}

void SysTick_1ms_Handler(void) {
    g_tick_ms++;
}

uint32_t GetTick_ms(void) {
    return g_tick_ms;
}

void Delay_ms(uint32_t ms) {
    uint32_t start = g_tick_ms;
    while ((g_tick_ms - start) < ms) {
        __NOP();
    }
}
