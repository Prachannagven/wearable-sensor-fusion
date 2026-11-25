#include "mpu6050.h"
#include "i2c_f4.h"
#include "stm32f4xx.h"

volatile uint8_t  imu_tick = 0;
volatile uint32_t ms_ticks = 0;

void SysTick_Handler(void)
{
    ms_ticks++;
    if (ms_ticks % 10 == 0) imu_tick = 1;      /* 100 Hz */
}

void Tick_Init(uint32_t cpu_hz)
{
    SysTick->LOAD = cpu_hz / 1000UL - 1;       /* 1 ms */
    SysTick->VAL  = 0;
    SysTick->CTRL = SysTick_CTRL_CLKSOURCE_Msk | SysTick_CTRL_TICKINT_Msk | SysTick_CTRL_ENABLE_Msk;
}

static void delay_ms(uint32_t ms) { uint32_t t = ms_ticks; while ((ms_ticks - t) < ms) { } }

int8_t MPU6050_Init(void)
{
    uint8_t who = 0;
    if (I2C1_ReadRegs(MPU_ADDR7, 0x75, &who, 1) || who != 0x68) return -1;   /* WHO_AM_I */

    if (I2C1_WriteReg(MPU_ADDR7, 0x6B, 0x80)) return -1;   /* PWR_MGMT_1: device reset */
    delay_ms(100);
    I2C1_WriteReg(MPU_ADDR7, 0x6B, 0x01);                  /* wake, clock = gyro X PLL */
    delay_ms(10);
    I2C1_WriteReg(MPU_ADDR7, 0x1A, 0x03);                  /* CONFIG: DLPF ~44 Hz accel / 42 Hz gyro */
    I2C1_WriteReg(MPU_ADDR7, 0x19, 9);                     /* SMPLRT_DIV: 1 kHz / (1+9) = 100 Hz */
    I2C1_WriteReg(MPU_ADDR7, 0x1B, 0x08);                  /* GYRO_CONFIG: +/-500 deg/s */
    I2C1_WriteReg(MPU_ADDR7, 0x1C, 0x10);                  /* ACCEL_CONFIG: +/-8 g */
    return 0;
}

int8_t MPU6050_Read(ImuSample *s)
{
    uint8_t b[14];
    if (I2C1_ReadRegs(MPU_ADDR7, 0x3B, b, 14)) return -1;
    int16_t ax = (int16_t)((b[0]  << 8) | b[1]),  ay = (int16_t)((b[2]  << 8) | b[3]),  az = (int16_t)((b[4]  << 8) | b[5]);
    int16_t gx = (int16_t)((b[8]  << 8) | b[9]),  gy = (int16_t)((b[10] << 8) | b[11]), gz = (int16_t)((b[12] << 8) | b[13]);
    s->ax = ax / ACC_LSB_PER_G;   s->ay = ay / ACC_LSB_PER_G;   s->az = az / ACC_LSB_PER_G;
    s->gx = gx / GYR_LSB_PER_DPS; s->gy = gy / GYR_LSB_PER_DPS; s->gz = gz / GYR_LSB_PER_DPS;
    return 0;
}
