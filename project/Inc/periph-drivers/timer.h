#ifndef TIMER_H
#define TIMER_H
#include <stdint.h>

/* Start after clock setup. Unsigned subtraction gives wrapping elapsed time. */
void SysTick_1ms_Init(void);
void SysTick_1ms_Handler(void);
uint32_t GetTick_ms(void);
uint32_t Timer_NowUs(void);
void Delay_ms(uint32_t ms);
void Delay_us(uint32_t us);
#endif
