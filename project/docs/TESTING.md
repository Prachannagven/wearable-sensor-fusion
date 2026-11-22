# Verification

All three modes built in µVision 5.43 with Arm Compiler 6.24 with zero warnings or errors. Six native C test executables passed. The MAX30100, GPS, UART, OLED and bus timing checks below require the physical board.

Run [the host tests](../tests/README.md) and build the three modes in Keil before the bench checks.

1. **Blinky.** With sensors disconnected, flash the blinky mode. Confirm that the LED changes every 500 ms and `debug_core_hz=8000000`. If testing the optional HSE/PLL configuration, verify `debug_core_hz=72000000` with the correct source and confirm HSI fallback with the source absent.
2. **Sensor test.** Flash the default mode. Confirm a CSV header and a record every second on USART1. Expect MPU ID 104 and BMP ID 88 with status 0. The optional MAX30100 reports ID 17 and the OLED should display the IDs. A GPS producing valid RMC/GGA sentences increments `debug_gps_sentences`, including an accepted no-fix message.
3. **Fault injection.** Power down before changing wiring. Retest with the MPU6050 removed while preserving bus pull-ups, then with BMP280 removed. The MPU should NACK. SPI can still transfer with a disconnected sensor, but the returned ID should fail validation. Verify the LED and CSV continue. Use a controlled bus fixture to test SCL/SDA held low, then release it and check that the next probes recover.
4. **Full system.** Reflash with all sensors wired. Leave it stationary for calibration. Check the validity bits and collect steady walking, running, stairs, reference BPM and GPS logs. Compare them against labeled readings. For emergency logic, use a safe instrumented fixture or recorded motion and confirm that acknowledgment clears a latched event.
5. **Timing.** Inspect `debug_scheduler_missed` and UART drop counts under continuous acquisition and a display refresh. Use a logic analyzer to check I²C receive lengths, SPI mode, bus timing and telemetry cadence.

CSV bus status codes are decimal.

| Code | Meaning |
| --- | --- |
| 0 | Success |
| 1 | Timeout |
| 2 | I²C NACK |
| 3 | Bus or device-data error |
| 4 | Arbitration lost |
| 5 | Stuck I²C bus |
| 6 | Overrun |
| 7 | Invalid configuration or argument |
| 8 | Unexpected identity value |
| 9 | Device or sample not yet ready |

A supported sensor can have a successful ID response before producing valid measurements. An unplugged device can show a nonzero ID if its data line is pulled high. Use the status field for the pass criterion.
