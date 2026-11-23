# Four-person work split

| Contributor | Owned paths | Dependencies | Deliverable and tests |
| --- | --- | --- | --- |
| P1, drivers | `Inc/board_config.h`, both `periph-drivers/` and `sensor-drivers/` trees, their test directories, `WIRING.md`, `REGISTER_CONFIGURATION.md` | Board schematic, device packs and shared measurement formats | Register-level RCC, GPIO, I2C, SPI, UART and timer APIs. Verify IDs, pin mapping, configuration, timeouts, recovery, conversion and timestamp validity for MPU-9250, AK8963, BMP280, MAX30100, NEO-6M and OLED. |
| P2, signal processing | Both `signal-processing/` trees, `tests/signal-processing/`, `ALGORITHMS.md` | Timestamped IMU, BMP280 and PPG records from P1 | Hardware-independent calibration, filtering, orientation, steps, cadence, dynamic acceleration, jerk, altitude trend, motion features and heart rate. Verify units, start-up behavior, invalid inputs, drift, timing gaps and output against recorded samples. |
| P3, classification | Both `classification/` trees, `Inc/thresholds.h`, `tests/classification/`, `STATE_TRANSITIONS.md` | P2 fast inertial features and slower feature windows, P4 acknowledgement input | Independently testable activity and fall machines plus direction estimation. Tune hysteresis and confidence with labeled trials and report false positives, false negatives and latency. |
| P4, integration | `Inc/app_config.h`, `Inc/app_types.h`, both `app/` trees, `Src/main.c`, `tools/`, `tests/integration/`, project README, `ARCHITECTURE.md`, `WORK_SPLIT.md`, `TESTING.md`, `KEIL_SETUP.md`, `INTEGRATION.md` | Public APIs agreed with P1–P3 | Scheduler, multi-rate acquisition, queue and validity policy, global snapshots, OLED views, UART output, CSV logger and dashboard. Verify Keil builds, end-to-end timing, faults, presentation and CPU/Flash/SRAM budgets. |

## Handoffs and integration checkpoints

1. Agree on sensor axes, units, timebase, acquisition rates and validity before tuning anything. P1 provides raw diagnostic traces and board bring-up results.
2. P2 tests conversion, filters and feature timing on traces. Agree with P3 on the fast motion inputs for impact detection and the slower activity windows.
3. P3 checks transition traces independently of display or UART, including short impacts, normal movements, inactivity and acknowledgment.
4. P4 wires modules together and measures missed deadlines, dropped samples, telemetry overhead, Flash and SRAM. Verify an alert remains latched across an activity change and clears on acknowledgment.

The shared API comprises measurement, feature, classification and published-state records in `Inc/app_types.h`. Sensor calls use the stable `Sensor_Status_t` codes. P1 publishes only usable measurements, P2 propagates validity per feature, P3 emits an unknown result on insufficient evidence and P4 keeps freshness separate from validity. See the data ownership rules in [Architecture](ARCHITECTURE.md).

## Git and review

| Contributor | Recommended branch |
| --- | --- |
| P1 | `feature/drivers` |
| P2 | `feature/signal-processing` |
| P3 | `feature/classification` |
| P4 | `feature/integration` |

Use `main` for integration. Keep changes within the relevant ownership paths. P4 maintains `app_types.h` with agreement from all four contributors. Require review from affected owners before changing shared headers or public APIs, cross-module pin assignments in `board_config.h`, or timing and sampling assumptions in `app_config.h`. Include affected producers, consumers, tests and serialization in the same change.

## Backlog

- **P1** Validate SPI and auxiliary I2C on the physical board. Decide whether MPU SPI DMA is needed, wire and test the optional data-ready signal, qualify self-test, and add timer and sensor tests as needed.
- **P2** Implement and test the pending calibration, filtering, orientation, step, altitude, feature and heart-rate modules. Validate the extracted magnetic hard-iron calibration on real captures. Magnetic fusion is optional.
- **P3** Implement and validate the activity FSM, direction estimation, four-state fall FSM and thresholds.
- **P4** Implement the scheduler, sensor, state and display managers, logging and dashboard tools, and integrate the fast fall path. Qualify the Arm Compiler 6 target and measure resource usage.
