#include "signal-processing/filters.h"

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

/* ---------- Median of 3 ---------- */
void Median3_Init(Median3 *f) { f->count = 0; f->b[0] = f->b[1] = f->b[2] = 0.0f; }

float Median3_Update(Median3 *f, float x)
{
    if (f->count == 0) { f->b[0] = f->b[1] = f->b[2] = x; f->count = 3; }
    else { f->b[0] = f->b[1]; f->b[1] = f->b[2]; f->b[2] = x; }
    float a = f->b[0], b = f->b[1], c = f->b[2];
    if (a > b) { float t = a; a = b; b = t; }
    if (b > c) { float t = b; b = c; c = t; }
    if (a > b) { b = a; }
    return b;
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

/* ---------- Median of 5 ---------- */
void Median5_Init(Median5 *f) { f->count = 0; f->idx = 0; }

float Median5_Update(Median5 *f, float x)
{
    f->b[f->idx] = x;
    f->idx = (uint8_t)((f->idx + 1) % 5);
    if (f->count < 5) f->count++;
    float t[5];
    for (uint8_t i = 0; i < f->count; i++) t[i] = f->b[i];
    for (uint8_t i = 1; i < f->count; i++) {          /* insertion sort */
        float v = t[i]; int8_t j = (int8_t)i - 1;
        while (j >= 0 && t[j] > v) { t[j + 1] = t[j]; j--; }
        t[j + 1] = v;
    }
    return t[f->count / 2];
}

/* ---------- Complementary filter ---------- */
void Comp_Init(CompFilter *f, float k, float start_angle_deg) { f->k = k; f->angle = start_angle_deg; }

float Comp_Update(CompFilter *f, float gyro_dps, float accel_angle_deg, float dt)
{
    f->angle = f->k * (f->angle + gyro_dps * dt) + (1.0f - f->k) * accel_angle_deg;
    return f->angle;
}
