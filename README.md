# Wearable Safety and Human Activity Monitoring System
## EEE G512 - Embedded System Design

This repository tracks progress for our ESD Project. `main` tracks progress of the firmware and testing of the stm32f407 discovery board, while auxillary branches may be used for feature addition, or in the case of `f103-dev`, a test of the abstracted sensor drivers on peripheral drivers built for the stm32f103.

## Goal
To create a device that can track steps, direction of movement and speed, as well as raise an alert if a crash is detected. The following sensors are to be used:
- MPU6050
- BMP280
- MAX30100
- Neo 6M GPS Module
- OLED Display
In addition, we may wire up a generic ESP32 to the system in order to send wireless signals.

The system will perform sensor fusion, filtering and thresholding to the extent necessary to execute the goal.
