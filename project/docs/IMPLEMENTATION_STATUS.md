# Implementation status

## Initial audit

Clean main at 2338c5b. The activity/fall and Madgwick branches are ancestors. Unmerged F103 work targets a different MCU. The original signal-processing branch contains legacy filters superseded in the active tree. CubeMX pin mapping and the independent test project are historical references outside the wearable target.

| Module | Initial state | Findings |
| --- | --- | --- |
| RCC, GPIO, I2C, SPI, UART | Partial | Register drivers existed. Clock constants assumed PLL success, DMA waits could hang, and the console lacked buffered receive. |
| Timer | Missing | Time lived in RCC. |
| MPU9250, BMP280, MAX30100/02, GPS, OLED | Partial | Acquisition and rendering existed. The application had incomplete freshness and scheduling. |
| AK8963 | Partial | SLV4 identification and fuse reads existed. Byte-at-a-time polling was unsuitable for fusion. |
| Filters, IMU/PPG conditioning, calibration | Partial | EMA, moving average, 6-axis Madgwick and magnetic extrema existed. Median filters and unqualified stationary calibration were in use. |
| Orientation, altitude, steps, features, heart rate | Missing | Empty or placeholder files. |
| Activity and fall FSMs | Partial | Transition logic and host tests existed. No application fed either FSM. |
| Direction, scheduler, sensor/state/display managers | Missing | Empty or placeholder modules. |
| Telemetry | Partial | Legacy encoder had no full-system producer. |
| Entry point | Partial | Bench diagnostic loop and fixed OLED values. |
| Laptop tools | Missing | Empty scripts or placeholders. |
| Keil integration | Broken | Empty application source group and inconsistent pack documentation. |

## Implementation and verification at the initial handoff

This table records the initial implementation pass. See [current verification and captures](TESTING.md) for subsequent board observations and build results.

| Module | Final status | Changes and evidence |
| --- | --- | --- |
| RCC | Unverified on hardware | HSI/HSE and 168 MHz PLL choices, bounded startup and live clock queries. All three target modes link. |
| GPIO, SPI and I2C | Unverified on hardware | GPIO pin/EXTI validation, configured SPI mode and bounded transfer completion, I2C recovery, receive sequences and seven-bit APIs. Check electrical and bus waveforms during bring-up. |
| UART and timer | Unverified on hardware | Interrupt RX/TX rings, error counters, SysTick and TIM2 clocks. The scheduler rollover test passes on host. |
| MPU-9250 and AK8963 | Unverified on hardware | Preserved MPU register driver. AK8963 now identifies and reads fuse through SLV4, then uses SLV0 shadow sampling with validity checks. |
| BMP280 | Unverified on hardware | Forced conversions, compensated pressure/temperature path, invalid ADC handling and safe signed arithmetic. Full-system altitude is computed by signal processing. |
| MAX30100/102 | Unverified on hardware | Variant IDs and setup, ordered FIFO batches, overflow recovery and timed PPG delivery. |
| NEO-6M | Complete for host parser checks, unverified on hardware | GGA/RMC parser, checksum and coordinate validation, speed, fix age and IRQ ring integration. Transport stub tests pass. |
| SSD1306 | Unverified on hardware | Preserved framebuffer drawing, added built-in compact text and bounded chunk refresh. |
| Calibration, filters, Madgwick and orientation | Complete for host checks | Stationary validity, bias, magnetic hard-iron API, 6/9-axis fusion, gyro-only propagation during invalid acceleration, timestamped dt, normalization and gravity estimates. |
| Steps, cadence, altitude, features and heart rate | Complete for host checks | Implemented and tested from synthetic inputs. Real motion, pressure and optical behavior remain unverified. |
| Activity, direction and fall FSMs | Complete for host checks | Preserved FSMs, centralized thresholds, added sensor evidence gates, independent fast fall updates, event counters and a latched acknowledgment path. Direction defaults to unknown pending mounting calibration. |
| Scheduler and state manager | Complete for host checks | Multi-rate dispatch, missed-release counts, freshness, results snapshots and end-to-end synthetic fast-fall test. |
| Sensor and display managers | Unverified on hardware | Bounded sample acquisition, health status, screen snapshots and buses serviced in foreground order. |
| Telemetry | Complete for host formatting checks | Fixed-point CSV encoder and validity/error masks. Preserved the legacy DMA packet API. USART3 wire output remains unverified. |
| Laptop tools | Complete for offline checks, unverified on live serial | CSV validation, mocked logging and fall alert, headless PNG generation and dashboard argument parsing exercised. |
| Keil integration | Complete for build checks | Blinky, Sensor Test and Full System compiled and linked using Arm Compiler 6.24. Physical download and SWD remain unverified. |

### Change inventory

- Added `madgwick.h/.c`, `display_manager.c`, `direction_estimation.c`, this audit, the host runner and tests for direction, scheduler, state manager, telemetry, NMEA, feature extraction, pulse, orientation and Madgwick.
- Completed the existing scheduler, sensor manager, state manager, timer, orientation, step, altitude, feature and heart-rate files. Modified the active drivers, processing and FSM APIs, entry point, laptop tools, target and debug configuration, startup stack, related tests and documentation.
- Moved the Madgwick implementation from within `filters.c` to its own module and relocated timebase functions from RCC to the timer module. Removed median-filter symbols from the active processing pipeline. No repository files were renamed or removed.
- Reconciled the original I2C IMU instructions with SPI2. Moved the default BMP280 routing from PB10/PB11 to I2C3 because PB10 is shared with the Discovery PDM microphone. The opt-in legacy wiring is documented.
- Added a 4 KiB startup stack, enabled MicroLIB and size optimization, and used bounded numeric formatting and the BMP280-range altitude calculation to fit the installed Keil Lite linker. The standard-library legacy helpers remain available to existing callers.

See [Verification](TESTING.md) for commands, linked sizes and hardware checks. [Integration contracts](INTEGRATION.md) documents API and CSV changes.
