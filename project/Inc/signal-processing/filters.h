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

/* ---- 3-point median (removes single-sample spikes) ---- */
typedef struct { float b[3]; uint8_t count; } Median3;
void  Median3_Init(Median3 *f);
float Median3_Update(Median3 *f, float x);

/* ---- Exponential moving average: y += alpha*(x-y), 0<alpha<=1 ---- */
typedef struct { float alpha, y; uint8_t primed; } Ema;
void  Ema_Init(Ema *f, float alpha);
float Ema_Update(Ema *f, float x);
float Ema_AlphaFromCutoff(float fc_hz, float fs_hz);

/* ---- Median of last 5 values (for BPM) ---- */
typedef struct { float b[5]; uint8_t count, idx; } Median5;
void  Median5_Init(Median5 *f);
float Median5_Update(Median5 *f, float x);

/* ---- Madgwick 6-axis orientation filter ----
 * The quaternion maps sensor-frame vectors into the reference frame. Gyro
 * input is in radians/s, accelerometer input is in g, and dt is in seconds. */
typedef struct {
    float beta;
    float q0, q1, q2, q3;
} MadgwickFilter;
void Madgwick_Init(MadgwickFilter *f, float beta, float ax, float ay, float az);
bool Madgwick_UpdateIMU(MadgwickFilter *f,
                        float gx, float gy, float gz,
                        float ax, float ay, float az, float dt);

#endif
