# Firmware architecture

`Src/main.c` initializes clock, I/O, timebase, console and sensors, then runs the cooperative foreground scheduler.

| Job | Period | Data flow |
| --- | --- | --- |
| IMU readiness | 5 ms | Burst-read when the 100 Hz MPU signals data-ready. Read the associated AK8963 shadow record. |
| Fusion and fall FSM | Every fresh IMU sample | Calibrate, fuse attitude and update fast inertial fall evidence. |
| PPG | 10 ms | Drain up to four FIFO samples in order. |
| Pressure | 40 ms | Read a completed forced conversion and start the next one. |
| GPS | Receiver nominally 1 Hz | USART2 ISR feeds a byte ring. The foreground parses NMEA. |
| Motion features | 100 ms | Evaluate the trailing two-second window. |
| Activity | 200 ms | Update movement and direction with validity-aware evidence. |
| OLED | 400 ms | Render a snapshot and flush one 32-byte chunk per foreground pass. |
| Telemetry | 200 ms | Queue one CSV snapshot on USART3. |

SysTick increments the shared millisecond clock and drives the buzzer pattern. TIM2 provides microseconds. EXTI0 latches the button. ISRs move bytes and update small shared variables. Processing, parsing and formatting run in foreground code.

The sensor manager owns acquisition and bus handles. The state manager owns processing and classifiers and publishes a by-value snapshot with freshness checks. Fall detection consumes the fast inertial stream and a short RMS envelope, independently of the activity window. The scheduler skips and counts missed releases. Bounded motion and altitude rings, the PPG FIFO and UART queues have explicit loss or freshness handling. A module absent at startup requires a reset after reconnecting. The target uses CMSIS and register drivers without HAL, LL or RTOS.
