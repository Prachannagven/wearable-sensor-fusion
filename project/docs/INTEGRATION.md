# Integration contracts

- P1 publishes IMU, compensated BMP280, PPG and GPS measurements. MPU accel/gyro and magnetic readings have independent timestamps. PPG timestamps currently describe FIFO service time. GPS position and speed report receipt time separately. Consumers must check each stream's freshness.
- P2 publishes orientation, motion features and heart rate. Preserve source timing and reset time-dependent calculations across unsuitable gaps.
- P3 updates the fall machine from fast motion evidence and the activity/direction classifier from slower windows. Send acknowledgment to the fall machine through the application.
- P4 schedules, snapshots and publishes. Pass state by instance or by value at module boundaries and use a defined handoff for any interrupt-shared buffers.

## Classification inputs and publication

- Call `ActivityFSM_Update` with fresh activity windows. Use cadence and altitude trend from valid `MotionFeatures_t` fields. The feature extractor supplies RMS and peak of gravity-removed acceleration over the window. The direction score is optional. When altitude is unavailable, convincing walking evidence can still produce `ACT_WALKING`.
- Call `FallFSM_Update` at the fast motion cadence. Use the fast total acceleration magnitude and its rate of change for impact evidence. Supply angular-rate magnitude and tilt change relative to the event pose if available, and supply a recent gravity-removed motion RMS for stillness. A single acceleration magnitude or an acceleration variance cannot substitute for that RMS. Barometric altitude and heart rate are optional. Set `pulse_valid` for each fresh BPM estimate once so the baseline tracks BPM updates at their own cadence.
- Use the same monotonic millisecond timebase for updates. Clear validity flags when records expire. Keep calling the FSMs with missing-data updates so their timers can expire and a gap interrupts stillness or freefall dwell. Pass the dismiss button as `alert_acknowledged` for the relevant update only.
- Populate a `Classification_t` snapshot with `ActivityFSM_Publish` and `FallFSM_Publish`, then set its timestamp. The fall record carries the onset time of the latest confirmed event even after acknowledgment. The active alert itself follows `fall_state`.

Add `Src/classification/activity_fsm.c` and `Src/classification/fall_fsm.c` to the firmware target and keep `Inc` on the include path. Each file in `tests/classification/` is a separate host test executable linked with its matching FSM source. Keep NaN and infinity handling enabled for the FSMs. With Arm Compiler 6, use `-fhonor-nans -fhonor-infinities` if the target uses fast floating-point defaults.

## UART compatibility

The current bring-up writes human-readable diagnostics. The separate telemetry serializer still emits the legacy CSV field order and the legacy binary frame (AA 55, one-byte payload length, native struct payload, little-endian CRC-16/CCITT). Binary receivers must match the compiler ABI, layout and byte order.

`Telemetry_SendFrame_DMA` takes direction separately and maps the new activity state to the old wire values for both formats. Wire codes are 0 unknown, 1 still, 2 walking forward, 3 walking backward, 4 ascent, 5 descent and 6 running. Walking with unknown direction maps to 0 because these frames have no generic walking code. Running direction is not encoded. Historical code 7 is retired and confirmed falls use the separate fall field, whose codes remain 0 through 3. A future format can add direction and explicit ABI-independent serialization with a protocol version.

The logger, plotting script and dashboard are pending. Keep diagnostic strings separate from machine-readable frames when integrating the tools.
