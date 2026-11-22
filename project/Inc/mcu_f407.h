#ifndef MCU_F407_H
#define MCU_F407_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>
#include "stm32f407xx.h"

/* STM32F407 Discovery HSE = 8 MHz -> SYSCLK = 168 MHz, AHB = 168 MHz, APB1 = 42 MHz, APB2 = 84 MHz */
#define MCU_SYSCLK_HZ  168000000U
#define MCU_AHB_HZ     168000000U
#define MCU_APB1_HZ    42000000U
#define MCU_APB2_HZ    84000000U

typedef enum {
    DRV_OK      = 0,
    DRV_ERR     = -1,
    DRV_TIMEOUT = -2,
    DRV_BUSY    = -3,
    DRV_PARAM   = -4
} Drv_Status_t;

/* Clock & SysTick Timing (bare-metal) */
Drv_Status_t SystemClock_168MHz_Init(void);
void         SysTick_1ms_Init(void);
void         SysTick_1ms_Handler(void);
uint32_t     GetTick_ms(void);
void         Delay_ms(uint32_t ms);

#ifdef __cplusplus
}
#endif

#endif /* MCU_F407_H */
