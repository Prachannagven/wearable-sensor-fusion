#ifndef BOARD_CONFIG_H
#define BOARD_CONFIG_H

#include "periph-drivers/rcc.h"

/* STM32F407 Discovery MB997 expansion header P1, 3.3 V logic. */
#define BOARD_IMU_SPI           SPI2
#define BOARD_IMU_SPI_GPIO      GPIOB
#define BOARD_IMU_SPI_SCK_PIN   (1U << 13)
#define BOARD_IMU_SPI_MISO_PIN  (1U << 14)
#define BOARD_IMU_SPI_MOSI_PIN  (1U << 15)
#define BOARD_IMU_SPI_AF        5U
#define BOARD_IMU_SPI_BAUD      (SPI_CR1_BR_2 | SPI_CR1_BR_0) /* APB1 42 MHz / 64 */
#define BOARD_IMU_CS_GPIO      GPIOB
#define BOARD_IMU_CS_PIN       (1U << 12)

/* PB10 is also the Discovery PDM microphone clock. The default uses I2C3. */
#ifndef BOARD_BAROMETER_SEPARATE_BUS
#define BOARD_BAROMETER_SEPARATE_BUS 0
#endif
#define BOARD_BAROMETER_I2C    I2C2 /* Optional legacy wiring: PB10/PB11 AF4. */
#define BOARD_PPG_DISPLAY_I2C  I2C3 /* PA8 SCL, PC9 SDA, AF4 */
#define BOARD_GPS_UART         USART2 /* PA2 TX, PA3 RX, AF7 */
#define BOARD_CONSOLE_UART     USART3 /* PD8 TX, PD9 RX, AF7 */

#define BOARD_LED_GREEN (1U << 12) /* PD12 */
#define BOARD_LED_RED   (1U << 14) /* PD14 */
#define BOARD_BUZZER    (1U << 8)  /* PE8 */
#define BOARD_BUTTON    (1U << 0)  /* PA0 */

#endif /* BOARD_CONFIG_H */
