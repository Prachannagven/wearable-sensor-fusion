#ifndef BOARD_CONFIG_H
#define BOARD_CONFIG_H

/* The legacy CMSIS device pack selects density through the target definition. */
#ifndef BOARD_DEVICE_HEADER
#define BOARD_DEVICE_HEADER "stm32f10x.h"
#endif
#include BOARD_DEVICE_HEADER

/* Default: STM32F103RBT6, Nucleo-style active-high PA5 LED. */
#define BOARD_LED_CLOCK RCC_APB2ENR_IOPAEN
#define BOARD_LED_PORT GPIOA
#define BOARD_LED_PIN 5u
#define BOARD_LED_ACTIVE_HIGH 1u

/* Default to HSI at 8 MHz. Opt in only after confirming the clock source. */
#ifndef BOARD_USE_HSE_PLL
#define BOARD_USE_HSE_PLL 0
#endif
#define BOARD_HSE_HZ 8000000u
#define BOARD_HSE_BYPASS 0u
#define BOARD_PLL_MULTIPLIER 9u

#define BOARD_I2C I2C1
#define BOARD_I2C_PORT GPIOB
#define BOARD_I2C_SCL 6u
#define BOARD_I2C_SDA 7u
#define BOARD_I2C_HZ 88000u /* ES096 repeated-START workaround. */
#define BOARD_SPI SPI2
#define BOARD_SPI_PORT GPIOB
#define BOARD_SPI_SCK 13u
#define BOARD_SPI_MISO 14u
#define BOARD_SPI_MOSI 15u
#define BOARD_BMP_CS 12u
#define BOARD_BMP_SPI_HZ 1000000u
#define BOARD_TELEMETRY USART1
#define BOARD_TELEMETRY_PORT GPIOA
#define BOARD_TELEMETRY_TX 9u
#define BOARD_TELEMETRY_RX 10u
#define BOARD_TELEMETRY_BAUD 115200u
#define BOARD_GPS USART3
#define BOARD_GPS_PORT GPIOB
#define BOARD_GPS_TX 10u
#define BOARD_GPS_RX 11u
#define BOARD_GPS_BAUD 9600u
#define BOARD_MPU_ADDRESS 0x68u
#define BOARD_PPG_ADDRESS 0x57u
#define BOARD_OLED_ADDRESS 0x3Cu
#endif
