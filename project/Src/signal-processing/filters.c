#include "signal-processing/filters.h"

#include <math.h>

/* ---------- Moving average ---------- */
void MovAvg_Init(MovAvg *f, uint8_t n)
{
    if (n < 1) n = 1;
    if (n > MA_MAX) n = MA_MAX;
    f->n = n; f->idx = 0; f->count = 0;
    for (uint8_t i = 0; i < MA_MAX; i++) f->buf[i] = 0.0f;
}

float MovAvg_Update(MovAvg *f, float x)
{
    f->buf[f->idx] = x;
    f->idx = (uint8_t)((f->idx + 1) % f->n);
    if (f->count < f->n) f->count++;
    /* Re-sum each time: n is tiny, and it avoids running-sum float drift. */
    float sum = 0.0f;
    for (uint8_t i = 0; i < f->count; i++) sum += f->buf[i];
    return sum / (float)f->count;   /* averages what it has during warm-up */
}

/* ---------- EMA ---------- */
void Ema_Init(Ema *f, float alpha) { f->alpha = alpha; f->y = 0.0f; f->primed = 0; }

float Ema_Update(Ema *f, float x)
{
    if (!f->primed) { f->y = x; f->primed = 1; }
    else f->y += f->alpha * (x - f->y);
    return f->y;
}

float Ema_AlphaFromCutoff(float fc_hz, float fs_hz)
{
    const float two_pi = 6.2831853f;
    float w = two_pi * fc_hz / fs_hz;
    return w / (w + 1.0f);
}
