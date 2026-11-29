# STM32F407 wearable activity and fall monitor

Open [final_project.uvprojx](final_project.uvprojx) in Keil with Arm Compiler 6. The default mode reports sensor IDs and acquisition counts. Select `APP_MODE=APP_MODE_FULL_SYSTEM` for fusion, activity and fall decisions, OLED and CSV. `APP_MODE=APP_MODE_BLINKY` checks the clock and scheduler with the green LED.

The MPU-9250 connects over SPI2 and reads the internal AK8963 through its auxiliary master. BMP280, MAX30100 and SSD1306 share I2C3 by default. The NEO-6M uses USART2. The laptop console uses USART3 at 115200 baud, 8-N-1.

[Wiring](docs/WIRING.md) · [Keil setup](docs/KEIL_SETUP.md) · [Testing](docs/TESTING.md) · [Architecture](docs/ARCHITECTURE.md) · [Work split](docs/WORK_SPLIT.md)

Pulse and fall results are engineering estimates. Validate sensor alignment, signal quality, thresholds and timing on the intended mount before use.
