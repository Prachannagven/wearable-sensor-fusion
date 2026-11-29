# Integration contracts

- `board_config.h` defines board routing. `app_config.h` selects the build mode, rates and calibration settings. `thresholds.h` centralizes the experimental decision thresholds.
- Acquisition uses wrapping monotonic timestamps. Acceleration is in g, classifier gyro in degrees/s, Madgwick gyro in radians/s, pressure in pascals and position in signed WGS84 degrees. The sensor manager estimates PPG times from the configured FIFO sample period.
- Drivers retain their status codes and legacy APIs. New I2C `*7` calls accept unshifted addresses. GPS initialization accepts a null DMA stream for the interrupt RX ring. The active application uses this path and the MAX batch-read and OLED chunk-flush APIs.
- The state manager consumes fresh samples once and publishes snapshots in the foreground. Shared types add yaw, quaternion validity, fast measurements and loss counters. Existing enum values and legacy `Telemetry_SendFrame_DMA` serialization are retained.
- Full-system CSV emits activity values 0 unknown, 1 still, 2 walking, 3 running, 4 upstairs and 5 downstairs. Direction values are 0 unknown, 1 forward and 2 backward. Fall values are 0 monitoring, 1 verification, 2 inactivity and 3 alert.
- The validity bitmap uses bit 0 tilt and inertial sample, bit 1 yaw, bit 2 step timing, bit 3 altitude, bit 4 BPM, bit 5 GPS fix and bit 6 motion window. The error bitmap uses bits 0–3 IMU, BMP, PPG and GPS health, bit 4 missed schedule, bit 5 motion history overrun, bit 6 PPG FIFO loss, bit 7 UART receive loss and bit 8 skipped telemetry.
- The logger and dashboard consume the schema from `Telemetry_CsvHeader`. Invalid measurements may be serialized as zero, so use their validity bits. The laptop tools display the activity and fall decisions made by the MCU.
