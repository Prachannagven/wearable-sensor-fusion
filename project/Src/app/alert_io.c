#include "app/alert_io.h"
#include <string.h>

#define BTN_DEBOUNCE_MS  200U

void AlertIO_Init(AlertIO_Handle_t *io,
                  GPIO_TypeDef *buzzer_port, uint16_t buzzer_pin,
                  GPIO_TypeDef *btn_port,    uint16_t btn_pin) {
    if (io == NULL) return;
    memset(io, 0, sizeof(AlertIO_Handle_t));
    io->buzzer_port = buzzer_port;
    io->buzzer_pin  = buzzer_pin;
    io->btn_port    = btn_port;
    io->btn_pin     = btn_pin;
    Buzzer_SetState(io, false);
}

void Buzzer_SetState(AlertIO_Handle_t *io, bool on) {
    if (io == NULL || io->buzzer_port == NULL) return;
    io->active_pattern = BUZZER_PATTERN_OFF;
    GPIO_WritePin(io->buzzer_port, io->buzzer_pin, on ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

void Buzzer_BeepPattern(AlertIO_Handle_t *io, Buzzer_Pattern_t pattern) {
    if (io == NULL) return;
    io->active_pattern   = pattern;
    io->pattern_timer_ms = 0U;
    if (pattern == BUZZER_PATTERN_OFF && io->buzzer_port != NULL) {
        GPIO_WritePin(io->buzzer_port, io->buzzer_pin, GPIO_PIN_RESET);
    }
}

void AlertIO_Tick_1ms(AlertIO_Handle_t *io) {
    if (io == NULL || io->buzzer_port == NULL || io->active_pattern == BUZZER_PATTERN_OFF) return;

    uint32_t t = io->pattern_timer_ms++;
    bool on = false;
    switch (io->active_pattern) {
        case BUZZER_PATTERN_SINGLE_BEEP:
            if (t < 120U) on = true;
            else io->active_pattern = BUZZER_PATTERN_OFF;
            break;
        case BUZZER_PATTERN_DOUBLE_BEEP:
            if (t < 100U || (t >= 200U && t < 300U)) on = true;
            else if (t >= 300U) io->active_pattern = BUZZER_PATTERN_OFF;
            break;
        case BUZZER_PATTERN_FALL_ALARM:
            on = ((t % 500U) < 250U);
            break;
        default:
            on = false;
            break;
    }
    GPIO_WritePin(io->buzzer_port, io->buzzer_pin, on ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

bool Button_IsDismissPressed(const AlertIO_Handle_t *io) {
    return (io != NULL) ? io->dismiss_pressed : false;
}

void Button_ClearDismissFlag(AlertIO_Handle_t *io) {
    if (io != NULL) io->dismiss_pressed = false;
}

void Button_EXTI_Callback(AlertIO_Handle_t *io, uint32_t now_ms) {
    if (io == NULL) return;
    if ((now_ms - io->last_btn_tick_ms) >= BTN_DEBOUNCE_MS) {
        io->last_btn_tick_ms = now_ms;
        io->dismiss_pressed  = true;
    }
}
