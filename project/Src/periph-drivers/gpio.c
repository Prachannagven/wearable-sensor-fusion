#include "periph-drivers/gpio.h"

static uint8_t gpio_pin_to_idx(uint16_t pin) {
    for (uint8_t i = 0U; i < 16U; i++) {
        if ((pin & (1U << i)) != 0U) return i;
    }
    return 0U;
}

void GPIO_EnablePortClock(GPIO_TypeDef *port) {
    if (port == GPIOA)      RCC->AHB1ENR |= RCC_AHB1ENR_GPIOAEN;
    else if (port == GPIOB) RCC->AHB1ENR |= RCC_AHB1ENR_GPIOBEN;
    else if (port == GPIOC) RCC->AHB1ENR |= RCC_AHB1ENR_GPIOCEN;
    else if (port == GPIOD) RCC->AHB1ENR |= RCC_AHB1ENR_GPIODEN;
    else if (port == GPIOE) RCC->AHB1ENR |= RCC_AHB1ENR_GPIOEEN;
    else if (port == GPIOF) RCC->AHB1ENR |= RCC_AHB1ENR_GPIOFEN;
    else if (port == GPIOG) RCC->AHB1ENR |= RCC_AHB1ENR_GPIOGEN;
    else if (port == GPIOH) RCC->AHB1ENR |= RCC_AHB1ENR_GPIOHEN;
    (void)RCC->AHB1ENR;
}

static uint8_t gpio_port_to_exti_src(GPIO_TypeDef *port) {
    if (port == GPIOA)      return 0U;
    else if (port == GPIOB) return 1U;
    else if (port == GPIOC) return 2U;
    else if (port == GPIOD) return 3U;
    else if (port == GPIOE) return 4U;
    else if (port == GPIOF) return 5U;
    else if (port == GPIOG) return 6U;
    else if (port == GPIOH) return 7U;
    return 0U;
}

Drv_Status_t GPIO_InitPin(const GPIO_PinCfg_t *cfg) {
    if (cfg == NULL || cfg->port == NULL || (cfg->pin == 0U || (cfg->pin & (cfg->pin - 1U)) != 0U)) return DRV_PARAM;

    GPIO_EnablePortClock(cfg->port);
    uint8_t idx = gpio_pin_to_idx(cfg->pin);
    uint32_t pos2 = idx * 2U;

    cfg->port->MODER &= ~(3U << pos2);
    cfg->port->MODER |= ((uint32_t)cfg->mode << pos2);

    cfg->port->OTYPER &= ~(1U << idx);
    cfg->port->OTYPER |= ((uint32_t)cfg->otype << idx);

    cfg->port->OSPEEDR &= ~(3U << pos2);
    cfg->port->OSPEEDR |= ((uint32_t)cfg->speed << pos2);

    cfg->port->PUPDR &= ~(3U << pos2);
    cfg->port->PUPDR |= ((uint32_t)cfg->pull << pos2);

    if (cfg->mode == GPIO_MODE_AF) {
        uint8_t afr_idx = idx / 8U;
        uint32_t afr_shift = (idx % 8U) * 4U;
        cfg->port->AFR[afr_idx] &= ~(0xFU << afr_shift);
        cfg->port->AFR[afr_idx] |= (((uint32_t)cfg->af & 0xFU) << afr_shift);
    }

    if (cfg->exti_edge != GPIO_EXTI_NONE) {
        RCC->APB2ENR |= RCC_APB2ENR_SYSCFGEN;
        uint8_t cr_idx = idx / 4U;
        uint32_t cr_shift = (idx % 4U) * 4U;
        SYSCFG->EXTICR[cr_idx] &= ~(0xFU << cr_shift);
        SYSCFG->EXTICR[cr_idx] |= ((uint32_t)gpio_port_to_exti_src(cfg->port) << cr_shift);

        uint32_t line_mask = (1U << idx);
        if (cfg->exti_edge == GPIO_EXTI_RISING || cfg->exti_edge == GPIO_EXTI_BOTH) {
            EXTI->RTSR |= line_mask;
        } else {
            EXTI->RTSR &= ~line_mask;
        }
        if (cfg->exti_edge == GPIO_EXTI_FALLING || cfg->exti_edge == GPIO_EXTI_BOTH) {
            EXTI->FTSR |= line_mask;
        } else {
            EXTI->FTSR &= ~line_mask;
        }
        EXTI->PR = line_mask;
        EXTI->IMR |= line_mask;
    }

    return DRV_OK;
}

void GPIO_WritePin(GPIO_TypeDef *port, uint16_t pin, GPIO_PinState_t state) {
    if (port == NULL) return;
    if (state == GPIO_PIN_SET) {
        port->BSRR = (uint32_t)pin;
    } else {
        port->BSRR = ((uint32_t)pin << 16);
    }
}

GPIO_PinState_t GPIO_ReadPin(GPIO_TypeDef *port, uint16_t pin) {
    if (port == NULL) return GPIO_PIN_RESET;
    return ((port->IDR & pin) != 0U) ? GPIO_PIN_SET : GPIO_PIN_RESET;
}

void GPIO_TogglePin(GPIO_TypeDef *port, uint16_t pin) {
    if (port == NULL) return;
    port->ODR ^= (uint32_t)pin;
}
