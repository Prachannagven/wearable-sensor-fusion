#ifndef PERIPH_TIMER_H
#define PERIPH_TIMER_H
#include <stdbool.h>
#include <stdint.h>
bool timer_init(uint32_t clock_hz);
uint32_t timer_ms(void);
/* Modulo-32-bit uptime in microseconds. For foreground bus deadlines. */
uint32_t timer_us(void);
static inline bool time_due(uint32_t now, uint32_t deadline)
{
    return now - deadline < UINT32_C(0x80000000);
}
#endif
