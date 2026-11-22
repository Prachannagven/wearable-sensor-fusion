#ifndef DRV_GPIO_H
#define DRV_GPIO_H

#ifdef __cplusplus
extern "C" {
#endif

#include "mcu_f407.h"

typedef enum {
    GPIO_PIN_RESET = 0U,
    GPIO_PIN_SET   = 1U
} GPIO_PinState_t;

typedef enum {
    GPIO_MODE_INPUT  = 0x00U,
    GPIO_MODE_OUTPUT = 0x01U,
    GPIO_MODE_AF     = 0x02U,
    GPIO_MODE_ANALOG = 0x03U
} GPIO_Mode_t;

typedef enum {
    GPIO_OTYPE_PP = 0U,
    GPIO_OTYPE_OD = 1U
} GPIO_OType_t;

typedef enum {
    GPIO_SPEED_LOW       = 0x00U,
    GPIO_SPEED_MEDIUM    = 0x01U,
    GPIO_SPEED_FAST      = 0x02U,
    GPIO_SPEED_HIGH      = 0x03U
} GPIO_Speed_t;

typedef enum {
    GPIO_NOPULL = 0x00U,
    GPIO_PULLUP = 0x01U,
    GPIO_PULLDOWN = 0x02U
} GPIO_Pull_t;

typedef enum {
    GPIO_EXTI_NONE    = 0U,
    GPIO_EXTI_RISING  = 1U,
    GPIO_EXTI_FALLING = 2U,
    GPIO_EXTI_BOTH    = 3U
} GPIO_ExtiEdge_t;

typedef struct {
    GPIO_TypeDef   *port;
    uint16_t        pin;        /* Bitmask (e.g., (1U << 7)) */
    GPIO_Mode_t     mode;
    GPIO_OType_t    otype;
    GPIO_Speed_t    speed;
    GPIO_Pull_t     pull;
    uint8_t         af;         /* Alternate function 0..15 when mode == GPIO_MODE_AF */
    GPIO_ExtiEdge_t exti_edge;
} GPIO_PinCfg_t;

void            GPIO_EnablePortClock(GPIO_TypeDef *port);
Drv_Status_t    GPIO_InitPin(const GPIO_PinCfg_t *cfg);
void            GPIO_WritePin(GPIO_TypeDef *port, uint16_t pin, GPIO_PinState_t state);
GPIO_PinState_t GPIO_ReadPin(GPIO_TypeDef *port, uint16_t pin);
void            GPIO_TogglePin(GPIO_TypeDef *port, uint16_t pin);

#ifdef __cplusplus
}
#endif

#endif /* DRV_GPIO_H */
