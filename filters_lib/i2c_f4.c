#include "i2c_f4.h"
#include "stm32f4xx.h"          /* CMSIS device header: register definitions only */

#define TIMEOUT 100000UL
#define WAIT(cond)  do { uint32_t t_ = TIMEOUT; while (!(cond)) { if (--t_ == 0) { i2c_recover(); return -1; } } } while (0)

static void i2c_recover(void)
{
    I2C1->CR1 |= I2C_CR1_STOP;
    I2C1->CR1 |= I2C_CR1_SWRST;
    I2C1->CR1 &= ~I2C_CR1_SWRST;
    I2C1->CR1 |= I2C_CR1_PE;
}

void I2C1_Init(void)
{
    RCC->AHB1ENR |= RCC_AHB1ENR_GPIOBEN;
    RCC->APB1ENR |= RCC_APB1ENR_I2C1EN;

    /* PB8, PB9: alternate function, open-drain, high speed, pull-up, AF4 */
    GPIOB->MODER   = (GPIOB->MODER   & ~((3u << 16) | (3u << 18))) | (2u << 16) | (2u << 18);
    GPIOB->OTYPER |= (1u << 8) | (1u << 9);
    GPIOB->OSPEEDR |= (3u << 16) | (3u << 18);
    GPIOB->PUPDR   = (GPIOB->PUPDR   & ~((3u << 16) | (3u << 18))) | (1u << 16) | (1u << 18);
    GPIOB->AFR[1]  = (GPIOB->AFR[1]  & ~(0xFFu)) | (4u << 0) | (4u << 4);

    I2C1->CR1 = I2C_CR1_SWRST;  I2C1->CR1 = 0;            /* reset peripheral */
    I2C1->CR2   = APB1_HZ / 1000000UL;                    /* APB1 freq in MHz */
    I2C1->CCR   = I2C_CCR_FS | (APB1_HZ / (3UL * 400000UL));   /* fast mode 400 kHz, duty 2:1 */
    I2C1->TRISE = (APB1_HZ / 1000000UL) * 300UL / 1000UL + 1; /* 300 ns max rise time */
    I2C1->CR1  |= I2C_CR1_PE;
}

static int8_t start_addr(uint8_t addr7, uint8_t read)
{
    I2C1->CR1 |= I2C_CR1_START;
    WAIT(I2C1->SR1 & I2C_SR1_SB);
    I2C1->DR = (uint8_t)((addr7 << 1) | read);
    WAIT(I2C1->SR1 & I2C_SR1_ADDR);
    return 0;
}
static inline void clear_addr(void) { (void)I2C1->SR1; (void)I2C1->SR2; }

int8_t I2C1_WriteReg(uint8_t addr7, uint8_t reg, uint8_t val)
{
    I2C1->CR1 |= I2C_CR1_ACK;
    if (start_addr(addr7, 0)) return -1;
    clear_addr();
    WAIT(I2C1->SR1 & I2C_SR1_TXE);  I2C1->DR = reg;
    WAIT(I2C1->SR1 & I2C_SR1_TXE);  I2C1->DR = val;
    WAIT(I2C1->SR1 & I2C_SR1_BTF);
    I2C1->CR1 |= I2C_CR1_STOP;
    return 0;
}

int8_t I2C1_ReadRegs(uint8_t addr7, uint8_t reg, uint8_t *buf, uint8_t len)
{
    I2C1->CR1 |= I2C_CR1_ACK;
    I2C1->CR1 &= ~I2C_CR1_POS;

    /* 1) write the register pointer */
    if (start_addr(addr7, 0)) return -1;
    clear_addr();
    WAIT(I2C1->SR1 & I2C_SR1_TXE);  I2C1->DR = reg;
    WAIT(I2C1->SR1 & I2C_SR1_BTF);

    /* 2) repeated start, read */
    if (len == 1) {
        I2C1->CR1 &= ~I2C_CR1_ACK;
        if (start_addr(addr7, 1)) return -1;
        clear_addr();
        I2C1->CR1 |= I2C_CR1_STOP;
        WAIT(I2C1->SR1 & I2C_SR1_RXNE);  buf[0] = (uint8_t)I2C1->DR;
    } else if (len == 2) {
        I2C1->CR1 |= I2C_CR1_POS;
        if (start_addr(addr7, 1)) return -1;
        I2C1->CR1 &= ~I2C_CR1_ACK;           /* ACK off must come after ADDR is set, before clearing it */
        clear_addr();
        WAIT(I2C1->SR1 & I2C_SR1_BTF);
        I2C1->CR1 |= I2C_CR1_STOP;
        buf[0] = (uint8_t)I2C1->DR;  buf[1] = (uint8_t)I2C1->DR;
        I2C1->CR1 &= ~I2C_CR1_POS;
    } else {
        if (start_addr(addr7, 1)) return -1;
        clear_addr();
        uint8_t i = 0, left = len;
        while (left > 3) { WAIT(I2C1->SR1 & I2C_SR1_RXNE); buf[i++] = (uint8_t)I2C1->DR; left--; }
        WAIT(I2C1->SR1 & I2C_SR1_BTF);        /* 3 bytes left */
        I2C1->CR1 &= ~I2C_CR1_ACK;
        buf[i++] = (uint8_t)I2C1->DR;         /* byte N-2 */
        WAIT(I2C1->SR1 & I2C_SR1_BTF);
        I2C1->CR1 |= I2C_CR1_STOP;
        buf[i++] = (uint8_t)I2C1->DR;         /* byte N-1 */
        buf[i++] = (uint8_t)I2C1->DR;         /* byte N   */
    }
    I2C1->CR1 |= I2C_CR1_ACK;
    return 0;
}
