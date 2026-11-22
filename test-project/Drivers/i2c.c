#include "i2c.h"

#define I2C_TIMEOUT_COUNT 100000U

static I2C_Status_t wait_flag(uint32_t flag)
{
    uint32_t timeout = I2C_TIMEOUT_COUNT;

    while (!(I2C1->SR1 & flag)) {

        uint32_t sr1 = I2C1->SR1;

        if (sr1 & I2C_SR1_AF)
            return I2C_NACK;

        if (sr1 & (I2C_SR1_BERR | I2C_SR1_ARLO))
            return I2C_BUS_ERROR;

        if (--timeout == 0)
            return I2C_TIMEOUT;
    }

    return I2C_OK;
}

static void clear_addr(void)
{
    volatile uint32_t dummy;

    dummy = I2C1->SR1;
    dummy = I2C1->SR2;

    (void)dummy;
}

static I2C_Status_t abort_transfer(I2C_Status_t status)
{
    I2C1->CR1 |= I2C_CR1_STOP;

    // Clear the relevant error flags.
    I2C1->SR1 &= ~(I2C_SR1_AF |
                   I2C_SR1_BERR |
                   I2C_SR1_ARLO);

    I2C1->CR1 |= I2C_CR1_ACK;

    return status;
}

void I2C1_Init(uint32_t pclk1_hz)
{
    uint32_t freq_mhz = pclk1_hz / 1000000U;

    // 1. Enable GPIOB and I2C1 clocks.
    RCC->AHB1ENR |= RCC_AHB1ENR_GPIOBEN;
    RCC->APB1ENR |= RCC_APB1ENR_I2C1EN;

    (void)RCC->APB1ENR;

    // 2. Configure PB8 and PB9 as alternate function.
    GPIOB->MODER &= ~((3U << 16) | (3U << 18));
    GPIOB->MODER |=  ((2U << 16) | (2U << 18));

    // 3. Open-drain outputs.
    GPIOB->OTYPER |= (1U << 8) | (1U << 9);

    // 4. High output speed.
    GPIOB->OSPEEDR |= (3U << 16) | (3U << 18);

    // 5. Weak internal pull-ups as a supplement.
    // External pull-ups are still recommended.
    GPIOB->PUPDR &= ~((3U << 16) | (3U << 18));
    GPIOB->PUPDR |=  ((1U << 16) | (1U << 18));

    // 6. Select alternate function AF4.
    GPIOB->AFR[1] &= ~((0xFU << 0) | (0xFU << 4));
    GPIOB->AFR[1] |=  ((4U << 0) | (4U << 4));

    // 7. Reset I2C1 peripheral.
    RCC->APB1RSTR |= RCC_APB1RSTR_I2C1RST;
    RCC->APB1RSTR &= ~RCC_APB1RSTR_I2C1RST;

    // 8. Configure I2C while disabled.
    I2C1->CR1 = 0;

    // Peripheral input clock frequency (MHz).
    I2C1->CR2 = freq_mhz & 0x3FU;

    // Standard mode, approximately 100 kHz.
    I2C1->CCR = pclk1_hz / (2U * 100000U);

    // Maximum SCL rise time in standard mode.
    I2C1->TRISE = freq_mhz + 1U;

    // Required reserved bit in OAR1.
    I2C1->OAR1 = (1U << 14);

    // 9. Enable peripheral and ACK.
    I2C1->CR1 = I2C_CR1_PE | I2C_CR1_ACK;
}

I2C_Status_t I2C1_ReadRegister(
    uint8_t device_addr,
    uint8_t reg_addr,
    uint8_t *data)
{
    I2C_Status_t status;
    uint32_t timeout = I2C_TIMEOUT_COUNT;

    if (data == 0 || device_addr > 0x7F)
        return I2C_BUS_ERROR;

    // Wait until the bus is free.
    while (I2C1->SR2 & I2C_SR2_BUSY) {
        if (--timeout == 0)
            return I2C_TIMEOUT;
    }

    // 1. Generate START.
    I2C1->CR1 |= I2C_CR1_START;

    status = wait_flag(I2C_SR1_SB);
    if (status != I2C_OK)
        return abort_transfer(status);

    // 2. Send 7-bit address + write bit.
    I2C1->DR = (uint8_t)(device_addr << 1);

    status = wait_flag(I2C_SR1_ADDR);
    if (status != I2C_OK)
        return abort_transfer(status);

    clear_addr();

    // 3. Send register address.
    status = wait_flag(I2C_SR1_TXE);
    if (status != I2C_OK)
        return abort_transfer(status);

    I2C1->DR = reg_addr;

    // Wait for register-address transmission.
    status = wait_flag(I2C_SR1_BTF);
    if (status != I2C_OK)
        return abort_transfer(status);

    // 4. Repeated START, no STOP yet.
    I2C1->CR1 |= I2C_CR1_START;

    status = wait_flag(I2C_SR1_SB);
    if (status != I2C_OK)
        return abort_transfer(status);

    // 5. Address device in read mode.
    I2C1->DR = (uint8_t)((device_addr << 1) | 1U);

    status = wait_flag(I2C_SR1_ADDR);
    if (status != I2C_OK)
        return abort_transfer(status);

    // 6. Single-byte master receiver sequence.
    // ACK must be cleared before ADDR is cleared.
    // Keep this sequence uninterrupted.
    uint32_t primask = __get_PRIMASK();
    __disable_irq();

    I2C1->CR1 &= ~I2C_CR1_ACK;
    clear_addr();
    I2C1->CR1 |= I2C_CR1_STOP;

    __set_PRIMASK(primask);

    // 7. Wait for the single data byte.
    status = wait_flag(I2C_SR1_RXNE);
    if (status != I2C_OK)
        return abort_transfer(status);

    *data = (uint8_t)I2C1->DR;

    // Restore ACK for subsequent transactions.
    I2C1->CR1 |= I2C_CR1_ACK;

    return I2C_OK;
}
