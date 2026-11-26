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

/* ---------- Madgwick IMU filter ---------- */
static bool normalize4(float *a, float *b, float *c, float *d)
{
    const float norm = sqrtf((*a) * (*a) + (*b) * (*b) + (*c) * (*c) + (*d) * (*d));
    if (!isfinite(norm) || norm <= 1.0e-6f) return false;
    *a /= norm; *b /= norm; *c /= norm; *d /= norm;
    return true;
}

void Madgwick_Init(MadgwickFilter *f, float beta, float ax, float ay, float az)
{
    const float norm = sqrtf(ax * ax + ay * ay + az * az);
    if (!isfinite(norm) || norm <= 1.0e-6f) {
        f->beta = beta;
        f->q0 = 1.0f; f->q1 = 0.0f; f->q2 = 0.0f; f->q3 = 0.0f;
        return;
    }

    ax /= norm; ay /= norm; az /= norm;
    const float roll = atan2f(ay, az);
    const float pitch = atan2f(-ax, sqrtf(ay * ay + az * az));
    const float cr = cosf(roll * 0.5f), sr = sinf(roll * 0.5f);
    const float cp = cosf(pitch * 0.5f), sp = sinf(pitch * 0.5f);
    f->beta = beta;
    f->q0 = cr * cp;
    f->q1 = sr * cp;
    f->q2 = cr * sp;
    f->q3 = sr * sp;
    (void)normalize4(&f->q0, &f->q1, &f->q2, &f->q3);
}

bool Madgwick_UpdateIMU(MadgwickFilter *f,
                        float gx, float gy, float gz,
                        float ax, float ay, float az, float dt)
{
    if (f == NULL || !isfinite(gx) || !isfinite(gy) || !isfinite(gz) ||
        !isfinite(ax) || !isfinite(ay) || !isfinite(az) || dt < 0.0f) return false;

    float q0 = f->q0, q1 = f->q1, q2 = f->q2, q3 = f->q3;
    const float accel_norm = sqrtf(ax * ax + ay * ay + az * az);
    if (!isfinite(accel_norm) || accel_norm <= 1.0e-6f) return false;
    ax /= accel_norm; ay /= accel_norm; az /= accel_norm;

    float qDot0 = 0.5f * (-q1 * gx - q2 * gy - q3 * gz);
    float qDot1 = 0.5f * ( q0 * gx + q2 * gz - q3 * gy);
    float qDot2 = 0.5f * ( q0 * gy - q1 * gz + q3 * gx);
    float qDot3 = 0.5f * ( q0 * gz + q1 * gy - q2 * gx);

    const float f1 = 2.0f * (q1 * q3 - q0 * q2) - ax;
    const float f2 = 2.0f * (q0 * q1 + q2 * q3) - ay;
    const float f3 = 2.0f * (0.5f - q1 * q1 - q2 * q2) - az;
    float s0 = -2.0f * q2 * f1 + 2.0f * q1 * f2;
    float s1 =  2.0f * q3 * f1 + 2.0f * q0 * f2 - 4.0f * q1 * f3;
    float s2 = -2.0f * q0 * f1 + 2.0f * q3 * f2 - 4.0f * q2 * f3;
    float s3 =  2.0f * q1 * f1 + 2.0f * q2 * f2;
    if (!normalize4(&s0, &s1, &s2, &s3)) s0 = s1 = s2 = s3 = 0.0f;
    qDot0 -= f->beta * s0;
    qDot1 -= f->beta * s1;
    qDot2 -= f->beta * s2;
    qDot3 -= f->beta * s3;

    q0 += qDot0 * dt;
    q1 += qDot1 * dt;
    q2 += qDot2 * dt;
    q3 += qDot3 * dt;
    if (!normalize4(&q0, &q1, &q2, &q3)) return false;
    f->q0 = q0; f->q1 = q1; f->q2 = q2; f->q3 = q3;
    return true;
}
