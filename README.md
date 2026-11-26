## Hardware Pinout (STM32F407 Discovery)

> **Note:** Avoid `I2C1` (`PB6`/`PB9`) and `SPI1` (`PA5`/`PA6`/`PA7`) on the STM32F407 Discovery board as they conflict with onboard peripherals. All sensors share a common `GND`.

### 1. MPU-92/65 (IMU) — `I2C2`
| Module Pin | Function | STM32F407 Pin | Notes |
| :--- | :--- | :--- | :--- |
| `VCC` | Power | `3.3V` | Use `3.3V` (or `5V` only if breakout has an onboard regulator) |
| `GND` | Ground | `GND` | Common ground |
| `SCL` | I2C Clock | `PB10` | `I2C2_SCL` (4.7 kOhm pull-up to `3.3V`) |
| `SDA` | I2C Data | `PB11` | `I2C2_SDA` (4.7 kOhm pull-up to `3.3V`) |
| `AD0` / `SDO` | I2C Address | `GND` (or `3.3V`) | `GND` = `0x68`, `3.3V` = `0x69` |
| `NCS` | SPI Chip Select | `3.3V` (or NC) | Must remain high to keep chip in I2C mode |
| `INT` | Data Ready | `PE7` (optional) | Not required for blocking bring-up |
| `EDA` / `ECL` / `FSYNC` | Aux I2C / Sync | Unconnected | Unused |

### 2. HW-611 (BMP280 / BME280 Barometer) — `I2C2`
| Module Pin | Function | STM32F407 Pin | Notes |
| :--- | :--- | :--- | :--- |
| `VCC` | Power | `3.3V` | `3.3V` only (do not connect to `5V`) |
| `GND` | Ground | `GND` | Common ground |
| `SCL` | I2C Clock | `PB10` | Shared with MPU-92/65 on `I2C2` |
| `SDA` | I2C Data | `PB11` | Shared with MPU-92/65 on `I2C2` |
| `CSB` | Mode Select | `3.3V` | Pull high to enable I2C mode (`GND` selects SPI) |
| `SDO` | I2C Address | `GND` (or `3.3V`) | `GND` = `0x76`, `3.3V` = `0x77` |

### 3. MAX30100 / MAX30102 (PPG / Heart Rate) — `I2C3`
| Module Pin | Function | STM32F407 Pin | Notes |
| :--- | :--- | :--- | :--- |
| `VIN` / `VCC` | Power | `3.3V` | Check board silkscreen (`3.3V`–`5V` if onboard LDO is present) |
| `GND` | Ground | `GND` | Common ground |
| `SCL` | I2C Clock | `PA8` | `I2C3_SCL` |
| `SDA` | I2C Data | `PC9` | `I2C3_SDA` |
| `INT` | Interrupt | Unconnected | Optional for FIFO-ready interrupts |
| `IRD` / `RD` | LED Test Pins | Unconnected | Unused |

### 4. NFP1315-51A (I2C 128x64 OLED) — `I2C3`
| Module Pin | Function | STM32F407 Pin | Notes |
| :--- | :--- | :--- | :--- |
| `VCC` / `VDD` | Power | `3.3V` | `3.3V` |
| `GND` | Ground | `GND` | Common ground |
| `SCL` / `SCK` | I2C Clock | `PA8` | Shared with MAX3010x on `I2C3` (address `0x3C` or `0x3D`) |
| `SDA` | I2C Data | `PC9` | Shared with MAX3010x on `I2C3` |
| `RES` (if present) | Reset | `3.3V` (or `PD11`) | Omitted on most 4-pin I2C OLED modules |

### 5. GY-GPS6MV2 (NEO-6M GPS) — `USART2` (9600 baud)
| Module Pin | Function | STM32F407 Pin | Notes |
| :--- | :--- | :--- | :--- |
| `VCC` | Power | `3.3V` (or `5V`) | Module includes an onboard `3.3V` regulator |
| `GND` | Ground | `GND` | Common ground |
| `TX` | GPS Transmit | `PA3` (`USART2_RX`) | Cross-connect: GPS `TX` -> STM32 `RX` |
| `RX` | GPS Receive | `PA2` (`USART2_TX`) | Cross-connect: GPS `RX` -> STM32 `TX` |

### 6. Laptop Serial Console & Alerts
| Peripheral | Function | STM32F407 Pin | Notes |
| :--- | :--- | :--- | :--- |
| **USB-to-UART** (`USART3`, 115200 baud) | TX / RX | `PD8` (`TX`), `PD9` (`RX`) | `PD8` -> Adapter `RX`, `PD9` -> Adapter `TX`, common `GND` |
| **Buzzer** | Fall / Status Alert | `PE8` | Connect negative pin to `GND` |
| **Dismiss Button** | Clear Fall Alert | `PA0` | Onboard blue User button |
| **Status LEDs** | Indicators | `PD12`, `PD13`, `PD14`, `PD15` | Onboard Green, Orange, Red, Blue LEDs |
