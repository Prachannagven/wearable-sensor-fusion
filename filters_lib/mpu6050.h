/* mpu6050.h - MPU6050 setup + read, on top of i2c_f4 (no HAL). Output units: g, deg/s. */
#ifndef MPU6050_H
#define MPU6050_H
#include <stdint.h>

typedef struct { float ax, ay, az, gx, gy, gz; } ImuSample;   /* g, deg/s */

#define MPU_ADDR7    0x68      /* AD0 pin low; 0x69 if AD0 high */
#define ACC_LSB_PER_G   4096.0f   /* +/-8 g: wide enough that fall impacts don't clip */
#define GYR_LSB_PER_DPS 65.5f     /* +/-500 deg/s */

int8_t MPU6050_Init(void);                 /* 0 = OK, -1 = no response / wrong WHO_AM_I */
int8_t MPU6050_Read(ImuSample *s);         /* 0 = OK */

/* 100 Hz sample tick from SysTick (1 ms interrupt). */
void   Tick_Init(uint32_t cpu_hz);
extern volatile uint8_t  imu_tick;         /* set every 10 ms; main loop clears it */
extern volatile uint32_t ms_ticks;
#endif
