#include "board_config.h"
#include "periph-drivers/rcc.h"

#define CLOCK_STARTUP_POLLS 200000u
#define HSI_HZ 8000000u

static bool ready(volatile uint32_t *reg, uint32_t mask, uint32_t value)
{
    for (unsigned i = 0; i < CLOCK_STARTUP_POLLS; ++i) {
        if ((*reg & mask) == value) return true;
    }
    return false;
}

bool rcc_init(ClockRates *rates)
{
    bool configured = false;
    uint32_t sys = HSI_HZ;
    RCC->CR |= RCC_CR_HSION;
    if (!ready(&RCC->CR, RCC_CR_HSIRDY, RCC_CR_HSIRDY)) {
        *rates = (ClockRates){0};
        return false;
    }
    RCC->CFGR &= ~RCC_CFGR_SW;
    if (!ready(&RCC->CFGR, RCC_CFGR_SWS, 0u)) {
        *rates = (ClockRates){0};
        return false;
    }
    RCC->CR &= ~(RCC_CR_PLLON | RCC_CR_HSEON);
    RCC->CFGR &= ~(RCC_CFGR_HPRE | RCC_CFGR_PPRE1 | RCC_CFGR_PPRE2);
#if BOARD_USE_HSE_PLL
    const uint32_t target = BOARD_HSE_HZ * BOARD_PLL_MULTIPLIER;
    if (BOARD_HSE_HZ >= 4000000u && BOARD_HSE_HZ <= 16000000u && BOARD_HSE_HZ % 1000000u == 0u &&
        BOARD_PLL_MULTIPLIER >= 2u && BOARD_PLL_MULTIPLIER <= 16u &&
        target <= 72000000u && (target <= 36000000u || target % 2000000u == 0u) &&
        ready(&RCC->CR, RCC_CR_PLLRDY | RCC_CR_HSERDY, 0u)) {
        RCC->CR = (RCC->CR & ~RCC_CR_HSEBYP) | (BOARD_HSE_BYPASS ? RCC_CR_HSEBYP : 0u);
        RCC->CR |= RCC_CR_HSEON;
        if (ready(&RCC->CR, RCC_CR_HSERDY, RCC_CR_HSERDY)) {
            FLASH->ACR = FLASH_ACR_PRFTBE | (target > 48000000u ? 2u : target > 24000000u);
            RCC->CFGR = (RCC->CFGR & ~(RCC_CFGR_PLLMULL | RCC_CFGR_PLLXTPRE)) |
                RCC_CFGR_PLLSRC | ((BOARD_PLL_MULTIPLIER - 2u) << 18) |
                (target > 36000000u ? RCC_CFGR_PPRE1_DIV2 : 0u);
            RCC->CR |= RCC_CR_PLLON;
            if (ready(&RCC->CR, RCC_CR_PLLRDY, RCC_CR_PLLRDY)) {
                RCC->CFGR |= RCC_CFGR_SW_PLL;
                configured = ready(&RCC->CFGR, RCC_CFGR_SWS, RCC_CFGR_SWS_PLL);
                if (configured) sys = target;
            }
        }
    }
    if (!configured) {
        RCC->CFGR &= ~RCC_CFGR_SW;
        if (!ready(&RCC->CFGR, RCC_CFGR_SWS, 0u)) {
            *rates = (ClockRates){0};
            return false;
        }
        RCC->CR &= ~(RCC_CR_PLLON | RCC_CR_HSEON);
        RCC->CFGR &= ~RCC_CFGR_PPRE1;
    }
#else
    configured = true;
#endif
    if (sys == HSI_HZ) FLASH->ACR = 0u;
    rates->core = sys;
    rates->apb1 = sys > 36000000u ? sys / 2u : sys;
    rates->apb2 = sys;
    rates->tim_apb1 = sys;
    SystemCoreClock = sys;
    return configured;
}

void rcc_enable(uint32_t apb1, uint32_t apb2)
{
    RCC->APB1ENR |= apb1;
    RCC->APB2ENR |= apb2;
    (void)RCC->APB2ENR;
    (void)RCC->APB1ENR;
}
