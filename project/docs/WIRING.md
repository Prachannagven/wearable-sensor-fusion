# STM32F103RBT6 wiring

Confirm the chip marking, board schematic and each breakout's power and logic voltage. Share ground between the target, sensors, serial adapter and SWD probe. The default bus routing is defined in `Inc/board_config.h`.

| Signal | STM32F103 pin | Connection |
| --- | --- | --- |
| I²C1 SCL/SDA | PB6/PB7 | MPU6050, MAX30100 and OLED on a shared open-drain bus |
| SPI2 SCK/MISO/MOSI | PB13/PB14/PB15 | BMP280 SCK/SDO/SDI |
| BMP280 CSB | PB12 | Active-low chip select, normally high |
| USART1 TX/RX | PA9/PA10 | Adapter RX/TX for telemetry and fall acknowledgment |
| USART3 TX/RX | PB10/PB11 | GPS RX/TX, respectively |
| Status LED | PA5 | Nucleo-style active-high LED assumed |
| SWDIO/SWCLK | PA13/PA14 | Debug probe |

- Set MPU6050 AD0 low for the default address `0x68`. AD0 high requires changing the bus address to `0x69`; the WHO_AM_I value remains `0x68`.
- Use suitable external pull-ups on SCL and SDA. Check parallel pull-ups on the breakouts and verify bus rise time with the final wiring.
- Use a BMP280 breakout with SDO and CSB exposed for four-wire SPI. Verify that `CSB` is idle high and that the breakout supports 3.3 V logic.
- The bare MAX30100 needs a 1.8 V core rail and a separate LED supply. Verify regulation and logic levels on the actual module before connection.
- Check the OLED controller and address. The firmware defaults to SSD1306 at `0x3C`. Set `APP_OLED_SH1106` for a 128×64 SH1106 module and verify column offset and initialization against that module.
- The USART1 adapter must use 3.3 V logic. Verify board jumpers before assuming its integrated virtual COM port routes to PA9/PA10.
- PA5 is a board assumption. Adjust its pin, GPIO clock enable and polarity together for other boards.

Device references: [STM32F103RB](https://www.st.com/en/microcontrollers-microprocessors/stm32f103rb.html), [MPU6050 register map](https://invensense.tdk.com/wp-content/uploads/2015/02/MPU-6000-Register-Map.pdf), [BMP280 datasheet](https://www.bosch-sensortec.com/media/boschsensortec/downloads/datasheets/bst-bmp280-ds001.pdf), [MAX30100 datasheet](https://www.analog.com/media/en/technical-documentation/data-sheets/MAX30100.pdf).
