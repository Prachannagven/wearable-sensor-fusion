/* filters.h - small, allocation-free filter blocks for the STM32F4 wearable.
 * All state lives in the structs, so you can create one per signal/axis. */
#ifndef FILTERS_H
#define FILTERS_H
#include <stdint.h>
#include <stdbool.h>

/* ---- Moving average of the last n samples (n <= MA_MAX) ---- */
#define MA_MAX 32
typedef struct { float buf[MA_MAX]; uint8_t n, idx, count; } MovAvg;
void  MovAvg_Init(MovAvg *f, uint8_t n);
float MovAvg_Update(MovAvg *f, float x);

/* ---- Exponential moving average: y += alpha*(x-y), 0<alpha<=1 ---- */
typedef struct { float alpha, y; uint8_t primed; } Ema;
void  Ema_Init(Ema *f, float alpha);
float Ema_Update(Ema *f, float x);
float Ema_AlphaFromCutoff(float fc_hz, float fs_hz);

/* Orientation filter declarations are kept available to existing callers. */
#include "signal-processing/madgwick.h"
#endif
