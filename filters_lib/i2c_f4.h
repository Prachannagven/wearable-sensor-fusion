/* i2c_f4.h - register-level I2C1 master driver for STM32F4 (no HAL).
 * Pins: PB8 = SCL, PB9 = SDA (AF4). Same bus can be shared by the
 * MPU6050 (0x68), MAX30102 (0x57) and the OLED (0x3C). */
#ifndef I2C_F4_H
#define I2C_F4_H
#include <stdint.h>

#define APB1_HZ  16000000UL    /* APB1 clock. 16 MHz = default HSI after reset. CHANGE if you set up the PLL. */

void    I2C1_Init(void);                                                   /* 400 kHz */
/* All return 0 on success, -1 on timeout/bus error (bus is reset automatically). */
int8_t  I2C1_WriteReg(uint8_t addr7, uint8_t reg, uint8_t val);
int8_t  I2C1_ReadRegs(uint8_t addr7, uint8_t reg, uint8_t *buf, uint8_t len);   /* len >= 1 */

#endif
