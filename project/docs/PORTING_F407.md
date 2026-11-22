# Porting to STM32F407

Keep the algorithm sources, GPS parser, sensor register protocols, state manager, scheduler and telemetry formatter. The sensor drivers consume the register I/O interface, and telemetry consumes a bounded write callback.

Implement the RCC, GPIO, pin routing, I²C, SPI, USART and timer backends against the F407 CMSIS device definitions. Replace the board bindings in the sensor manager and use a board configuration for the chosen Discovery pins. F407 peripheral clocks, interrupt priorities, timer behavior and I²C errata need a separate review. Replace the F1 pack startup and flash layout with the appropriate F407 package, ensuring a single vector table and one handler per interrupt.

Repeat blinky, sensor IDs, scope-based bus timing, UART loss tests and full-system calibration on the target board.
