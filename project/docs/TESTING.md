# Verification and test ownership

| Path | Owner | Status and intended checks |
| --- | --- | --- |
| `tests/periph-drivers/` | P1 | Test GPIO alternate functions, clock and timer behavior, bus timeouts, SPI CS timing and UART DMA. |
| `tests/sensor-drivers/` | P1 | Verify sensor IDs, reference inputs and invalid data on the physical board. |
| `tests/signal-processing/` | P2 | The host calibration test exercises hard-iron offsets and invalid samples. The filter test exercises IMU calibration, timestamp rollover and gaps, impact response, PPG waveform cleanup and BPM validity. Step and altitude checks remain pending. Cover validity, sampling gaps, timing and reference values. |
| `tests/classification/` | P3 | Existing FSM test placeholders await implementations. Exercise hysteresis, timing, unknown direction, false triggers and alert acknowledgment. |
| `tests/integration/` | P4 | Hardware diagnostic entry point, plus a host check for the shared types. Extend with recordings and real sensor-fault tests. |

The hardware runner supports modes 0–6. Mode 0 checks combined bring-up. Mode 1 checks GPIO and alerts. Mode 2 checks the UARTs. Mode 3 checks the I2C OLED. Mode 4 checks the SPI MPU-9250 and auxiliary AK8963. Modes 5 and 6 check the BMP280 and PPG respectively. Check MPU device ID 0x71, near-1 g acceleration magnitude at rest, near-zero stationary angular rate and changing magnetic field when rotating the board. Verify lost wiring yields bounded errors. Follow the separate target setup in [Keil setup](KEIL_SETUP.md).

For desktop verification use a C99 compiler with `project/Inc` on the include path. Compile and run `tests/integration/test_app_types.c` as its own executable. Compile and run `tests/signal-processing/test_calibration.c` with `Src/signal-processing/calibration.c` and the standard math library (use `-lm` where required). Compile and run `tests/signal-processing/test_filters.c` with `Src/signal-processing/filters.c`, `Src/signal-processing/imu_filter.c`, `Src/signal-processing/ppg_filter.c` and the standard math library. The target and diagnostic firmware require ARM startup and CMSIS device headers.
