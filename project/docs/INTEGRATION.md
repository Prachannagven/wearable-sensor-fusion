# Integration contracts

- P1 publishes IMU, compensated BMP280, PPG and GPS measurements. MPU accel/gyro and magnetic readings have independent timestamps. PPG timestamps currently describe FIFO service time. GPS position and speed report receipt time separately. Consumers must check each stream's freshness.
- P2 publishes orientation, motion features and heart rate. Preserve source timing and reset time-dependent calculations across unsuitable gaps.
- P3 updates the fall machine from fast motion evidence and the activity/direction classifier from slower windows. Send acknowledgment to the fall machine through the application.
- P4 schedules, snapshots and publishes. Pass state by instance or by value at module boundaries and use a defined handoff for any interrupt-shared buffers.

## UART compatibility

The current bring-up writes human-readable diagnostics. The separate telemetry serializer still emits the legacy CSV field order and the legacy binary frame (AA 55, one-byte payload length, native struct payload, little-endian CRC-16/CCITT). Binary receivers must match the compiler ABI, layout and byte order.

`Telemetry_SendFrame_DMA` takes direction separately and maps the new activity state to the old wire values for both formats. Wire codes are 0 unknown, 1 still, 2 walking forward, 3 walking backward, 4 ascent, 5 descent and 6 running. Walking with unknown direction maps to 0 because these frames have no generic walking code. Running direction is not encoded. Historical code 7 is retired and confirmed falls use the separate fall field, whose codes remain 0 through 3. A future format can add direction and explicit ABI-independent serialization with a protocol version.

The logger, plotting script and dashboard are pending. Keep diagnostic strings separate from machine-readable frames when integrating the tools.
