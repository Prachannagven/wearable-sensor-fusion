# STM32F407 Discovery wiring

Use the MCU signal names on the MB997 expansion headers. Check the schematic for the PCB revision. All modules and the USB-UART adapter share the target ground.

| Function | STM32F407VG pin | Connection |
| --- | --- | --- |
| MPU-9250 clock | PB13, SPI2 SCK AF5 | SCLK |
| MPU-9250 data to sensor | PB15, SPI2 MOSI AF5 | SDI, sometimes marked SDA |
| MPU-9250 data to MCU | PB14, SPI2 MISO AF5 | SDO, sometimes marked AD0 |
| MPU-9250 select | PB12, GPIO | nCS, active low. Pull up to the sensor logic rail for startup. |
| BMP280, MAX30100 and OLED clock | PA8, I2C3 SCL AF4 | SCL on all three modules |
| BMP280, MAX30100 and OLED data | PC9, I2C3 SDA AF4 | SDA on all three modules |
| GPS TX/RX | PA3 RX and PA2 TX, USART2 AF7 | Module TX to PA3, module RX to PA2, 9600 baud |
| Laptop TX/RX | PD9 RX and PD8 TX, USART3 AF7 | Adapter TX to PD9, adapter RX to PD8, 115200 baud, 8-N-1 |
| Buzzer | PE8, GPIO | Logic input to a suitable active-buzzer driver |
| Acknowledge | PA0 | Onboard blue user button |
| Indicator LEDs | PD12 and PD14 | Onboard green and red LEDs |
| Debug | PA13 SWDIO, PA14 SWCLK, NRST | Onboard ST-LINK |

The old root README listed the MPU on I2C2. The wearable uses SPI2 mode 0 at 656.25 kHz when APB1 runs at 42 MHz. The firmware polls data-ready, so MPU INT can remain unconnected. The AK8963 is internal to the MPU package connection and requires no external wiring.

The earlier BMP280 map used PB10/PB11. PB10 also clocks the Discovery's PDM microphone. The default puts the BMP280 on I2C3 with the PPG and OLED. An existing custom harness can select `BOARD_BAROMETER_SEPARATE_BUS=1` for PB10 SCL and PB11 SDA (AF4) after checking that both nets are accessible on that board and that audio is unused.

## Power and logic

- Verify the regulator, logic levels and pull-ups of each breakout. The connector marked 3V supplies nominal 3.0 V. Use a regulated supply appropriate to each module with common ground.
- Use external I2C pull-ups on a verified logic rail. For short wiring, 2.2–4.7 kΩ is a starting range. Account for breakout pull-ups in parallel and measure the 400 kHz rise time against the 300 ns limit. For BMP280, hold CSB high and strap SDO low for address 0x76 or high for 0x77. MAX30100/102 uses 0x57. SSD1306 uses 0x3C or 0x3D. All are seven-bit addresses.
- The bare MAX30100 requires 1.7–2.0 V core power and 3.1–5.0 V LED power, typically 1.8 V and 3.3 V. A breakout with I2C pull-ups to 1.8 V may fail the STM32 input-high requirement. The precise breakout circuits and supply arrangement still need inspection.
- Use a 3.3 V logic USB-UART adapter and verify GPS receiver logic and module power requirements. Use a driver appropriate to the buzzer current.
- The wiring leaves SWD, USB OTG FS and the onboard SPI1 accelerometer and codec control pins available.

[MB997 C-01 schematic](https://www.st.com/resource/en/schematic_pack/mb997-f407vgt6-c01_schematic.pdf) · [MB997 E-01 schematic](https://www.st.com/resource/en/schematic_pack/mb997-f407vgt6-e01_schematic.pdf) · [STM32F405/407 datasheet](https://www.st.com/resource/en/datasheet/stm32f407ve.pdf) · [MAX30100 datasheet](https://www.analog.com/media/en/technical-documentation/data-sheets/MAX30100.pdf)
