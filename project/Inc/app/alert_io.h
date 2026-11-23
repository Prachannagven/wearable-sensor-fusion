#ifndef ALERT_IO_H
#define ALERT_IO_H

#ifdef __cplusplus
extern "C" {
#endif

#include "app_types.h"
#include "periph-drivers/gpio.h"

typedef enum {
    BUZZER_PATTERN_OFF = 0,
    BUZZER_PATTERN_SINGLE_BEEP,
    BUZZER_PATTERN_DOUBLE_BEEP,
    BUZZER_PATTERN_FALL_ALARM
} Buzzer_Pattern_t;

typedef struct {
    GPIO_TypeDef    *buzzer_port;
    uint16_t         buzzer_pin;
    GPIO_TypeDef    *btn_port;
    uint16_t         btn_pin;
    Buzzer_Pattern_t active_pattern;
    uint32_t         pattern_timer_ms;
    uint32_t         last_btn_tick_ms;
    volatile bool    dismiss_pressed;
} AlertIO_Handle_t;

void AlertIO_Init(AlertIO_Handle_t *io,
                  GPIO_TypeDef *buzzer_port, uint16_t buzzer_pin,
                  GPIO_TypeDef *btn_port,    uint16_t btn_pin);
void Buzzer_SetState(AlertIO_Handle_t *io, bool on);
void Buzzer_BeepPattern(AlertIO_Handle_t *io, Buzzer_Pattern_t pattern);
void AlertIO_Tick_1ms(AlertIO_Handle_t *io);

bool Button_IsDismissPressed(const AlertIO_Handle_t *io);
void Button_ClearDismissFlag(AlertIO_Handle_t *io);
void Button_EXTI_Callback(AlertIO_Handle_t *io, uint32_t now_ms);

#ifdef __cplusplus
}
#endif

#endif /* ALERT_IO_H */
