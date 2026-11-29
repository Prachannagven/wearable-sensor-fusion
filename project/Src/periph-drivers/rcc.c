#include "periph-drivers/rcc.h"

static bool wait_mask(volatile const uint32_t *reg, uint32_t mask, uint32_t expected) {
    for (uint32_t n = 0; n < 500000U; ++n) {
        if ((*reg & mask) == expected) return true;
    }
    return false;
}

static bool select_clock(uint32_t sw, uint32_t sws) {
    RCC->CFGR = (RCC->CFGR & ~RCC_CFGR_SW) | sw;
    return wait_mask(&RCC->CFGR, RCC_CFGR_SWS, sws);
}

Drv_Status_t RCC_InitClock(RCC_ClockSource_t source) {
    if (source != RCC_CLOCK_HSI && source != RCC_CLOCK_HSE &&
        source != RCC_CLOCK_PLL_HSE && source != RCC_CLOCK_PLL_HSI) return DRV_PARAM;
    RCC->CR |= RCC_CR_HSION;
    if (!wait_mask(&RCC->CR, RCC_CR_HSIRDY, RCC_CR_HSIRDY) ||
        !select_clock(RCC_CFGR_SW_HSI, RCC_CFGR_SWS_HSI)) return DRV_TIMEOUT;
    RCC->CR &= ~RCC_CR_PLLON;
    if (!wait_mask(&RCC->CR, RCC_CR_PLLRDY, 0U)) return DRV_TIMEOUT;
    RCC->CFGR &= ~(RCC_CFGR_HPRE | RCC_CFGR_PPRE1 | RCC_CFGR_PPRE2);
    Drv_Status_t result = DRV_OK;
    const bool hse = source == RCC_CLOCK_HSE || source == RCC_CLOCK_PLL_HSE;
    if (hse) {
        RCC->CR |= RCC_CR_HSEON;
        if (!wait_mask(&RCC->CR, RCC_CR_HSERDY, RCC_CR_HSERDY)) result = DRV_TIMEOUT;
    }
    if (result == DRV_OK && source == RCC_CLOCK_HSE) {
        if (!select_clock(RCC_CFGR_SW_HSE, RCC_CFGR_SWS_HSE)) result = DRV_TIMEOUT;
    }
    if (result == DRV_OK && (source == RCC_CLOCK_PLL_HSE || source == RCC_CLOCK_PLL_HSI)) {
        RCC->APB1ENR |= RCC_APB1ENR_PWREN;
        (void)RCC->APB1ENR;
        PWR->CR |= PWR_CR_VOS;
        FLASH->ACR = FLASH_ACR_LATENCY_5WS | FLASH_ACR_PRFTEN | FLASH_ACR_ICEN | FLASH_ACR_DCEN;
        RCC->PLLCFGR = ((hse ? 8U : 16U) << RCC_PLLCFGR_PLLM_Pos) |
                       (336U << RCC_PLLCFGR_PLLN_Pos) |
                       (hse ? RCC_PLLCFGR_PLLSRC_HSE : 0U) |
                       (7U << RCC_PLLCFGR_PLLQ_Pos);
        RCC->CFGR |= RCC_CFGR_PPRE1_DIV4 | RCC_CFGR_PPRE2_DIV2;
        RCC->CR |= RCC_CR_PLLON;
        if (!wait_mask(&RCC->CR, RCC_CR_PLLRDY, RCC_CR_PLLRDY) ||
            !select_clock(RCC_CFGR_SW_PLL, RCC_CFGR_SWS_PLL)) result = DRV_TIMEOUT;
    }
    if (result != DRV_OK && select_clock(RCC_CFGR_SW_HSI, RCC_CFGR_SWS_HSI)) {
        RCC->CFGR &= ~(RCC_CFGR_HPRE | RCC_CFGR_PPRE1 | RCC_CFGR_PPRE2);
        RCC->CR &= ~RCC_CR_PLLON;
    }
    SystemCoreClockUpdate();
    return result;
}

Drv_Status_t SystemClock_168MHz_Init(void) { return RCC_InitClock(RCC_CLOCK_PLL_HSE); }

static uint32_t apb_hz(uint32_t encoded) {
    return encoded < 4U ? SystemCoreClock : SystemCoreClock >> (encoded - 3U);
}
uint32_t RCC_AHBHz(void) { return SystemCoreClock; }
uint32_t RCC_APB1Hz(void) { return apb_hz((RCC->CFGR & RCC_CFGR_PPRE1) >> RCC_CFGR_PPRE1_Pos); }
uint32_t RCC_APB2Hz(void) { return apb_hz((RCC->CFGR & RCC_CFGR_PPRE2) >> RCC_CFGR_PPRE2_Pos); }
