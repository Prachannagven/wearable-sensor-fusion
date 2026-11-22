# STM32F103 wearable firmware

The Keil target selects the STM32F103RBT6, Cortex-M3, and Arm Compiler 6. The default sensor-test mode blinks the board LED and sends one CSV probe record per second over USART1. Build and flash instructions are in [KEIL_SETUP.md](docs/KEIL_SETUP.md) and connections are in [WIRING.md](docs/WIRING.md).

- [Architecture](docs/ARCHITECTURE.md)
- [Signal processing and calibration](docs/ALGORITHMS.md)
- [Activity and emergency transitions](docs/STATE_TRANSITIONS.md)
- [Register inspection](docs/REGISTER_CONFIGURATION.md)
- [Memory usage](docs/MEMORY_USAGE.md)
- [Verification](docs/TESTING.md)
- [STM32F407 port](docs/PORTING_F407.md)

Install the laptop dependencies with `python -m pip install pyserial matplotlib`. For a new log, run `python project/tools/serial_logger.py COM5 --output capture.csv`. Plot a full-system capture with `python project/tools/plot_sensor_data.py capture.csv --save capture.png`. The logger recognizes both the sensor-test and full-system CSV formats.

This is experimental firmware. Fall detection, direction and optical heart-rate accuracy require labeled physical tests and calibration on the actual wearable.
