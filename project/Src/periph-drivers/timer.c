#include "board_config.h"
#include "periph-drivers/timer.h"

static volatile uint32_t milliseconds;

bool timer_init(uint32_t clock_hz)
{
    if (clock_hz < 1000000u || clock_hz % 1000000u != 0u) return false;
    TIM2->CR1 = 0u;
    TIM2->PSC = clock_hz / 1000000u - 1u;
    TIM2->ARR = 999u;
    TIM2->EGR = TIM_EGR_UG;
    TIM2->SR = 0u;
    milliseconds = 0u;
    TIM2->DIER = TIM_DIER_UIE;
    NVIC_SetPriority(TIM2_IRQn, 1u);
    NVIC_ClearPendingIRQ(TIM2_IRQn);
    NVIC_EnableIRQ(TIM2_IRQn);
    TIM2->CR1 = TIM_CR1_CEN;
    return true;
}

void TIM2_IRQHandler(void)
{
    TIM2->SR = 0u;
    ++milliseconds;
}

uint32_t timer_ms(void)
{
    return milliseconds;
}

uint32_t timer_us(void)
{
    uint32_t irq = __get_PRIMASK();
    __disable_irq();
    uint32_t ms = milliseconds;
    uint32_t count = TIM2->CNT;
    if ((TIM2->SR & TIM_SR_UIF) != 0u) {
        ++ms;
        count = TIM2->CNT;
    }
    __set_PRIMASK(irq);
    return ms * 1000u + count;
}
