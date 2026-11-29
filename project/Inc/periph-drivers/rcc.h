#ifndef RCC_H
#define RCC_H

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

/* Startup clock choices. PLL choices select 168 MHz with APB1/4 and APB2/2. */
typedef enum { RCC_CLOCK_HSI, RCC_CLOCK_HSE, RCC_CLOCK_PLL_HSE, RCC_CLOCK_PLL_HSI } RCC_ClockSource_t;
Drv_Status_t RCC_InitClock(RCC_ClockSource_t source);
Drv_Status_t SystemClock_168MHz_Init(void);
uint32_t RCC_AHBHz(void);
uint32_t RCC_APB1Hz(void);
uint32_t RCC_APB2Hz(void);
#include "periph-drivers/timer.h"

#ifdef __cplusplus
}
#endif

#endif /* RCC_H */
