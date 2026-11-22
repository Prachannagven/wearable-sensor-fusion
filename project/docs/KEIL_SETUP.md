# Build and run in Keil µVision 5

1. Verify that the MCU is marked STM32F103RBT6. This target expects 128 KiB Flash at `0x08000000` and 20 KiB SRAM at `0x20000000`.
2. Install Arm Compiler 6 and the packs `Keil::STM32F1xx_DFP@2.4.1` and `ARM::CMSIS@6.4.0` in Pack Installer.
3. Open `project/wearable-f103.uvprojx` and select `Target_1`. In Options for Target, verify STM32F103RB, Arm Compiler 6, C11 and little endian. The pack supplies the `STM32F10X_MD` definition and device/CMSIS include directories.
4. Confirm `APP_MODE_SENSOR_TEST` is selected in `Inc/app_config.h`. `APP_MODE_BLINKY` only needs the LED and TIM2. `APP_MODE_FULL_SYSTEM` enables sensor acquisition and classification. Set `APP_MODE` in the header for the firmware you want to flash.
5. Build (F7). The executable and HEX file appear in `Objects/`. The map is in `Listings/`.
6. Connect SWDIO, SWCLK, GND and target voltage reference. NRST is useful for connect-under-reset. Select the connected debug probe, such as ST-Link Debugger, under Options for Target → Debug, select SWD, and use a conservative SWD frequency initially. Under Utilities → Settings, select the STM32F10x medium-density 128 KiB Flash algorithm (`STM32F10x_128.FLM`).
7. Wire the devices as described in [WIRING.md](WIRING.md). Connect a 3.3 V UART adapter to USART1 and open a terminal at 115200 baud, 8N1, with no flow control. Flash the target and reset it. The configured LED changes state every 500 ms. The CSV header is sent once after reset and the first probe runs approximately 100 ms later.
8. Expect MPU6050 ID 104 (`0x68`) and BMP280 ID 88 (`0x58`), with corresponding status 0. If a sensor is absent, check the status and verify that subsequent records continue. See [TESTING.md](TESTING.md) for expected fault behavior.

## Import into another µVision project

Create the STM32F103RB Arm Compiler 6 target and add CMSIS:CORE and Device:Startup in Manage Run-Time Environment. Add `Inc` to C/C++ include paths, then add `Src/main.c` and all C sources grouped by their subdirectories. Use one pack-provided `startup_stm32f10x_md.s` and one `system_stm32f10x.c`. Select the Arm syntax assembler for the startup file. The checked-in RTE copies set a 2 KiB stack, zero heap and HSI reset clock. Keep those settings if importing the sources into a new target. In the default pack system file, comment out the active medium-density `SYSCLK_FREQ_72MHz` definition so the application RCC driver owns the clock switch.

## Keil Watch

Add `debug_clock_status`, `debug_core_hz`, `debug_mpu_id`, `debug_mpu_status`, `debug_bmp_id`, `debug_bmp_status`, `debug_max30100_id`, `debug_max30100_status`, `debug_oled_status`, `debug_i2c_error_count`, `debug_spi_error_count`, `debug_uart_dropped`, `debug_gps_sentences` and `debug_scheduler_missed`. In sensor-test mode, watch `debug_ppg_ir`, `debug_ppg_red` and `debug_ppg_raw_valid` for raw MAX30100 data. Full mode adds `debug_step_count`, `debug_movement_state`, `debug_emergency_state`, `debug_sensor_status` and `debug_ppg_lost`. Register-level checks are in [REGISTER_CONFIGURATION.md](REGISTER_CONFIGURATION.md).

Debugging between bytes while a serial bus is active can disrupt transactions. Set breakpoints between probes if inspecting hardware status.
