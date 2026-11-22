# Firmware architecture

| Layer | Responsibility |
| --- | --- |
| `Src/periph-drivers` | STM32F103 clock tree, GPIO/AFIO, hardware I²C/SPI/USART and TIM2 |
| `Src/sensor-drivers` | Device initialization and register protocols, GPS parsing and OLED rendering |
| `Src/algorithms` | Calibration inputs, orientation, filtering, steps, altitude, BPM, movement and fall state |
| `Src/app` and `Src/main.c` | Device binding, task release, sensor freshness, central state, output and test modes |

Device drivers use narrow register I/O adapters. The STM32 registers and interrupt setup are confined to the board/peripheral layer. USART1 transmits through a bounded interrupt-driven queue. USART3 receives bytes into an interrupt-driven queue for foreground parsing. TIM2 establishes a 1 ms tick. Calculation and display work run in the foreground.

The scheduler uses absolute release times. It counts skipped periods and runs an overdue task once. The IMU and PPG have 10 ms periods, BMP280 50 ms, feature and movement updates 200 ms, telemetry 200 ms, and OLED refresh 250 ms. GPS consumes a bounded number of bytes per scheduler pass. BPM is updated in the system snapshot at 1 Hz. OLED page chunks limit how long a single foreground pass spends on I²C display traffic.

The state manager retains the latest valid sample and applies per-sensor freshness limits. A PPG FIFO overrun invalidates the beat estimator. GPS freshness is independent of motion. The foreground owns the system snapshot and serializes it before returning to the loop. Hardware fault counters and scheduler misses are available in Keil Watch.
