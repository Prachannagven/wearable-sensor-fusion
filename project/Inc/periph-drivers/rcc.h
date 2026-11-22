#ifndef PERIPH_RCC_H
#define PERIPH_RCC_H
#include <stdbool.h>
#include <stdint.h>
typedef struct {
    uint32_t core, apb1, apb2, tim_apb1;
} ClockRates;
/* Returns false if the requested external-clock configuration fell back to HSI. */
bool rcc_init(ClockRates *rates);
void rcc_enable(uint32_t apb1, uint32_t apb2);
#endif
