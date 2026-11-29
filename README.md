# STM32F407 wearable sensor fusion

Bare-metal STM32F407 Discovery firmware for motion, altitude, pulse and GPS. The MCU runs Madgwick fusion, estimates steps and cadence, and publishes activity and independent fall decisions through an OLED and USART3 CSV.

- [Firmware and build modes](project/README.md)
- [Wiring and electrical requirements](project/docs/WIRING.md)
- [Keil setup and first hardware test](project/docs/KEIL_SETUP.md)
- [Audit and implementation status](project/docs/IMPLEMENTATION_STATUS.md)
- [Verification and laptop tools](project/docs/TESTING.md)
- [Final demonstration capture](outputs/demonstration.csv)
- [Original project plan](plan/plan.tex)

The active target is `project/final_project.uvprojx`. The CubeMX pin-mapping project, standalone bring-up project, archived drivers and original plan are references to prior work. The wearable target uses CMSIS and custom register-level drivers.
