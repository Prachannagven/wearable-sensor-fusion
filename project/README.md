# STM32F407 wearable activity and fall monitor

This firmware targets the STM32F407VG on the STM32F407 Discovery board. The application currently brings up the sensors, reports readings on UART and drives an OLED. Activity classification, step counting, orientation, heart-rate estimation and the independent fall detector are planned workstreams.

## Hardware

| Device | Interface |
| --- | --- |
| MPU-9250 accelerometer and gyroscope | SPI2 |
| AK8963 magnetometer inside the MPU-9250 | MPU-9250 auxiliary I2C master, diagnostic mode |
| BMP280 barometer | I2C2 |
| MAX30100 or MAX30102 PPG module | I2C3 |
| SSD1306/SSD1315-compatible OLED | I2C3 |
| NEO-6M GPS | USART2 |
| Serial console | USART3 |

[Wiring and pin assignments](docs/WIRING.md)

## Building

Use Keil µVision 5, Arm Compiler 6, CMSIS-Core and the STM32F4 device pack. The wearable source uses custom register-level drivers. Follow the setup guide to create the wearable target and select its entry point. The existing CubeMX and blinky projects are standalone references. The older plan and top-level driver headers are historical snapshots. [Keil setup](docs/KEIL_SETUP.md) · [Testing](docs/TESTING.md)

## Ownership

P1 owns peripheral and sensor drivers. P2 owns signal processing. P3 owns activity and emergency classification. P4 owns the application, tooling and integration. [Work split](docs/WORK_SPLIT.md) · [Architecture](docs/ARCHITECTURE.md)
