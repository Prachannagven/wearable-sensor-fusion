
#include "stm32f4xx.h"
#include "i2c.h"
#include "bmp280.h"

BMP280_t bmp280;

// Global volatile variables for debugger visibility.
volatile uint8_t sensor_id = 0;
volatile uint8_t sensor_address = 0;
volatile uint32_t sensor_status = 0;
volatile uint32_t read_count = 0;

static void delay(volatile uint32_t count)
{
    while (count--) {
        __NOP();
    }
}

static void LED_Init(void)
{
    RCC->AHB1ENR |= RCC_AHB1ENR_GPIODEN;

    // PD12 as output.
    GPIOD->MODER &= ~(3U << 24);
    GPIOD->MODER |=  (1U << 24);
}

int main(void)
{
    LED_Init();

    // Assumes APB1 = 16 MHz.
    I2C1_Init(16000000U);

    sensor_status = BMP280_Init(&bmp280);

    sensor_id = bmp280.chip_id;
    sensor_address = bmp280.address;

    while (1)
    {
        if (sensor_status == I2C_OK)
        {
            // Successful communication: toggle PD12.
            GPIOD->ODR ^= (1U << 12);

            // Re-read chip ID for continuous testing.
            sensor_status = BMP280_ReadRegister(
                &bmp280,
                BMP280_REG_ID,
                (uint8_t *)&sensor_id
            );

            if (sensor_status == I2C_OK)
                read_count++;
        }
        else
        {
            // Error: turn off green LED.
            GPIOD->ODR &= ~(1U << 12);
        }

        delay(1000000U);
    }
}
