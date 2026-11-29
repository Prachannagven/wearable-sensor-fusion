#include "periph-drivers/rcc.h"
#include "periph-drivers/timer.h"

static volatile uint32_t tick_ms;

void SysTick_1ms_Init(void) {
    const uint32_t apb = RCC_APB1Hz();
    const uint32_t timer_hz = apb == SystemCoreClock ? apb : 2U * apb;
    RCC->APB1ENR |= RCC_APB1ENR_TIM2EN;
    (void)RCC->APB1ENR;
    TIM2->CR1 = 0U;
    TIM2->PSC = timer_hz / 1000000U - 1U;
    TIM2->ARR = UINT32_MAX;
    TIM2->EGR = TIM_EGR_UG;
    TIM2->SR = 0U;
    TIM2->CR1 = TIM_CR1_CEN;
    (void)SysTick_Config(SystemCoreClock / 1000U);
}

void SysTick_1ms_Handler(void) { ++tick_ms; }
uint32_t GetTick_ms(void) { return tick_ms; }
uint32_t Timer_NowUs(void) { return TIM2->CNT; }

void Delay_us(uint32_t us) {
    const uint32_t start = Timer_NowUs();
    while (Timer_NowUs() - start < us) __NOP();
}

void Delay_ms(uint32_t ms) {
    const uint32_t start = GetTick_ms();
    while (GetTick_ms() - start < ms) __NOP();
}
