# Keil µVision 5 setup

1. Install Arm Compiler 6, CMSIS-Core (`ARM.CMSIS`, repository pack 6.4.0) and the STM32F4 device pack (`Keil.STM32F4xx_DFP`, repository pack 3.1.1). Pack archives are in `project/packs/`.
2. Create the wearable project in `project/` and select STM32F407VGTx and Arm Compiler 6. Select CMSIS CORE and Device Startup in Manage Run-Time Environment. Include exactly one STM32F407 startup assembly file and its matching `system_stm32f4xx.c`. Enable the Cortex-M4 single-precision FPU and the normal Arm C library for the floating-point diagnostic output.
3. Under Options for Target → C/C++ → Include Paths, add the following paths relative to `project/`. Let the device pack supply the CMSIS and STM32F4 device include paths. Define `STM32F407xx` if the selected pack and target do not provide it.

```text
.\Inc;.\Inc\periph-drivers;.\Inc\sensor-drivers;.\Inc\signal-processing;.\Inc\classification;.\Inc\app
```

4. Add `Src/main.c`, the implemented RCC, GPIO, I2C, SPI and UART sources, all six sensor sources in `Src/sensor-drivers/`, `Src/signal-processing/calibration.c`, `Src/signal-processing/filters.c`, `Src/signal-processing/imu_filter.c`, `Src/signal-processing/ppg_filter.c`, and `Src/app/alert_io.c` and `Src/app/telemetry.c`. Add pending modules as their implementations land. Set the default device Flash/RAM regions or retain a matching STM32F407VG linker configuration.
5. For a separate hardware diagnostic target substitute `tests/integration/hardware_main.c` for `Src/main.c`. Select a mode with a preprocessor define such as `TEST_MODE=4`. Each target uses one entry point and one set of interrupt handlers.

Keep NaN and infinity checks enabled for signal processing. If the target uses fast floating-point defaults, add `-fhonor-nans -fhonor-infinities` to the Arm Compiler 6 C options.

The tracked `test-project/test-blinky.uvprojx` and `cube-mx/project-pinmapping/MDK-ARM/project-pinmapping.uvproj` reference their own existing sources. They can be used independently. Building the wearable requires the target setup above. The inherited top-level `drivers/` snapshots and CubeMX HAL files are outside the wearable build.
