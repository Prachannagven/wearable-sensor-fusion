# Firmware architecture

```text
P1  Peripherals and sensors
    timestamped IMU, pressure, PPG and GPS measurements
                |
P2  Signal processing
    fast motion evidence and slower windowed features
                |
P3  Independent activity/direction and emergency classifiers
                |
P4  Scheduler, sensor coordination, SystemState, display and telemetry
```

P4 schedules every stage. Route each usable fast IMU update from P2 to the fall detector before batching slower activity features. The emergency FSM has independent timing and receives acknowledgment from the application. The GPS and heart-rate streams retain their own acquisition times. Keep sensor validity and age separate and handle tick rollover with unsigned subtraction.

Peripheral and sensor drivers can use CMSIS. Processing and classification may use standard C and the hardware-independent shared records. Classification may also use thresholds. No lower layer depends on the application. Integration converts private peripheral status to public sensor status at the driver boundary and keeps the latest status per stream. A busy or not-ready result is transient, and errors must be visible to the caller.

## Mutable state

| State or buffer | Owner and handoff |
| --- | --- |
| Bus and sensor handles | P1 drivers mutate the handles. P4 owns their lifetime and serializes foreground transactions. Interrupts use only the documented callback APIs. |
| GPS DMA byte ring | USART2 DMA writes bytes and the GPS driver consumes them in the foreground. Foreground code reads the published GPS record. |
| PPG sample FIFO and software ring | PPG driver owns copying and indexes. The app drains completed samples. Protect producer/consumer index changes if using DMA rather than foreground reads. |
| Telemetry transmit buffer | Telemetry owns it until the DMA completion handler releases it. P4 passes a foreground snapshot into the serializer. |
| Features and classifier history | Each P2 or P3 context has one writer and is passed by the application, with no shared global state between contexts. |
| Published `SystemState_t` | P4 state manager owns publication. Keep access in one foreground context, or protect multi-field transfer with a bounded critical section or synchronized buffer handoff. A volatile qualifier alone does not make a copy atomic. |

The firmware entry point is a polling bring-up application. It feeds the IMU and PPG filters from the existing drivers and reports their outputs through UART diagnostics. The managers, feature windows and classification modules are pending. [Integration contracts](INTEGRATION.md)
