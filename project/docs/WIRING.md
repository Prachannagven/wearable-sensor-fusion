# STM32F407 Discovery wiring

The wearable uses the MB997 STM32F407 Discovery expansion pins. Match the schematic to the PCB revision and verify the sensor breakout exposes 3.3 V-compatible signals. Use a common ground.

| Function | STM32F407 assignment | Device connection |
| --- | --- | --- |
| MPU-9250 SCLK | SPI2 PB13, AF5 | SCLK |
| MPU-9250 data in | SPI2 PB15, AF5 | SDI / MOSI |
| MPU-9250 data out | SPI2 PB14, AF5 | SDO / MISO, sometimes labeled AD0 |
| MPU-9250 chip select | PB12 GPIO, active low | nCS; keep high at idle and at boot |
| BMP280 | I2C2 PB10 SCL, PB11 SDA, AF4 | Address 0x76 or 0x77 in seven-bit notation |
| MAX30100/MAX30102 and OLED | I2C3 PA8 SCL, PC9 SDA, AF4 | PPG at 0x57; OLED at 0x3C or 0x3D |
| NEO-6M | USART2 PA2 TX, PA3 RX, AF7 | Cross TX/RX, 9600 baud |
| Console | USART3 PD8 TX, PD9 RX, AF7 | Cross TX/RX, 115200 baud, 3.3 V USB-UART |
| Alert GPIO | PE8 buzzer output, PA0 onboard user button | Board-specific buzzer interface and onboard acknowledge input |

The new MPU wiring assignment uses P1 header pins available on MB997. SPI2 uses mode 0 and APB1 divided by 64, about 656 kHz with the current clock configuration. The current target polls; an external MPU interrupt pin has not been assigned. The AK8963 is inside the MPU-9250 and is accessed via the MPU's auxiliary I2C master.

The BMP280 stays on I2C2. A future SPI barometer would need a separate chip-select GPIO, compatible mode and clock settings, and one serialized transaction owner. A transaction must finish shifting before releasing chip select. Use appropriate I2C pull-ups to the bus logic supply.

[ST MB997 C-01 schematic](https://www.st.com/resource/en/schematic_pack/mb997-f407vgt6-c01_schematic.pdf) · [ST STM32F405/407 datasheet](https://www.st.com/resource/en/datasheet/stm32f407ve.pdf)
