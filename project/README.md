# STM32F407 wearable activity and fall monitor

Open [final_project.uvprojx](final_project.uvprojx) in Keil with Arm Compiler 6. The checked-in target selects `APP_MODE=APP_MODE_FULL_SYSTEM` for fusion, activity and fall decisions, OLED and CSV. Select `APP_MODE=APP_MODE_SENSOR_TEST` for sensor IDs and acquisition counts or `APP_MODE=APP_MODE_BLINKY` to check the clock and scheduler with the green LED.

The MPU-9255 connects over SPI2 and reads the internal AK8963 through its auxiliary master. The driver also accepts the MPU-9250. BMP280, MAX30100 and SSD1306 share I2C3 by default. The NEO-6M uses USART2. The laptop console uses USART3 at 115200 baud, 8-N-1.

[Wiring](docs/WIRING.md) · [Keil setup](docs/KEIL_SETUP.md) · [Testing](docs/TESTING.md) · [Architecture](docs/ARCHITECTURE.md) · [Work split](docs/WORK_SPLIT.md)

Pulse and fall results are engineering estimates. Validate sensor alignment, signal quality, thresholds and timing on the intended mount before use.
