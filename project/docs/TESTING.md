# Verification and hardware bring-up

Run the host suite from the repository root with Python 3 and a native GCC or Clang.

```sh
python project/tests/run_host.py --cc gcc
```

The suite checks filter response and BPM, calibration, Madgwick 6-axis and 9-axis convergence and fallback, quaternion normalization, gravity and Euler angles, steps and cadence, pressure-to-height conversion, motion windows, activity transitions, direction, fall confirmation and rejection, ACK, scheduler rollover, snapshot staleness, NMEA parsing and CSV formatting. Tests use deterministic synthetic data. The NMEA and CSV tests use transport stubs.

## Executed checks

The native suite passed 17 checks with MinGW-w64 GCC 16.2.0, using C11, optimization and warnings as errors. It includes a synthetic IMU sequence through calibration, fusion, fall confirmation, state publication and acknowledgment. The altitude test compares the BMP280-range calculation with the full formula over an 81 by 81 grid from 30 to 110 kPa and enforces 2.5 cm agreement.

All modes were rebuilt with Keil µVision 5.43 and Arm Compiler 6.24. Each linked with zero errors and zero warnings after size optimization and MicroLIB. Earlier builds hit the Lite linker limit. The final builds use bounded fixed-point telemetry formatting, a compact numeric NMEA parser and a pressure-range altitude calculation.

| Mode | Code bytes | Read-only data bytes | Initialized bytes | Zero-initialized bytes | Flash bytes | Main SRAM bytes |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| Blinky | 1,386 | 442 | 4 | 4,104 | 1,832 | 4,108 |
| Sensor Test | 19,412 | 680 | 4 | 18,048 | 20,096 | 18,052 |
| Full System | 31,412 | 1,100 | 8 | 18,048 | 32,520 | 18,056 |

Flash is code plus read-only and initialized data. Main SRAM is initialized plus zero-initialized data, including the startup stack. These values come from linker reports. Peak stack and execution time require board measurements.

To reproduce, set the target C/C++ mode define and run Rebuild or use the following command with UV4 on PATH and a preexisting build directory.

```powershell
UV4.exe -r project/final_project.uvprojx -t Target_1 -o build/keil.log
```

Cppcheck 2.22.0 reported zero application findings in the full-system configuration with warning, performance and portability checks. The CMSIS GCC header's linker-symbol pointer comparison finding was suppressed.

```powershell
$cmsis = 'cube-mx/project-pinmapping/Drivers/CMSIS'
cppcheck --std=c11 --platform=unix32 --enable=warning,performance,portability --suppress=missingIncludeSystem '--suppress=comparePointers:*/cmsis_gcc.h' -DAPP_MODE=3 -D__GNUC__=16 -Iproject/Inc "-I$cmsis/Include" "-I$cmsis/Device/ST/STM32F4xx/Include" project/Src
```

The laptop smoke test verified malformed-row rejection, mocked CSV logging and fall alert output. Full System has streamed live CSV over the USB-to-UART adapter. The final [demonstration capture](../../outputs/demonstration.csv) renders with the offline plotter. The recorded GPS tests did not contain a valid position fix.

## Laptop tools

`pyserial` provides COM-port access and `matplotlib` provides plotting. They are laptop-only dependencies.

```sh
python -m pip install pyserial matplotlib
python project/tools/serial_logger.py COM8 run.csv --baud 115200
python project/tools/plot_sensor_data.py outputs/demonstration.csv --output demonstration.png
python project/tools/dashboard.py COM8 --baud 115200 --log live.csv
```

Run these commands from the repository root. Replace `COM8` with the port assigned to your adapter and use a different output filename for each session. The logger and dashboard each need exclusive use of the serial port. The logger validates each CSV row, writes a header, records valid rows and reports new fall alerts. The dashboard shows recent samples and the MCU's current alert. A simulator replay can exercise host software without a head-mounted setup or physical fall.

## Hardware verification checklist

| Check | Expected observation |
| --- | --- |
| Clock and SWD | Blinky switches PD12 every 500 ms. The debugger can halt and resume on SWD. |
| Boot IDs | MPU-9250 0x71 or MPU-9255 0x73, AK 0x48, BMP 0x58, MAX30100 0x11 or 30102 0x15. OLED shows 407 in sensor-test mode. |
| UART and GPS | USART3 reports IDs and counters. USART2 accrues valid NMEA checksums, then a position fix outdoors. |
| I2C timing | Both lines idle high. At 400 kHz rise time is ≤300 ns. Scope the one-, two- and multi-byte reads, including repeated START and final NACK/STOP. |
| MPU and AK8963 | About 100 samples/s. Verify ±g on each axis and yaw response under known rotations. Remove magnetic evidence and check pitch/roll continuity. |
| PPG | Stable contact yields plausible BPM on the OLED and CSV. Remove the finger and check that the BPM validity bit clears. Check FIFO loss under delayed service. |
| Pressure and movement | Hold pressure steady for the baseline, repeat a known height change, count steps manually and compare walking/running/stairs traces with timestamps. |
| Fall path | Replay labeled or controlled fixture motion and quiet periods. Check candidate rejection, latched alert, persistent counters and both acknowledgments. |
| Timing and faults | Scope IMU sample intervals during OLED and telemetry traffic, measure worst-case task duration, and exercise disconnect/reconnect and stuck-bus recovery. |

Follow the [Keil procedure](KEIL_SETUP.md) for the first hardware test. Synthetic transitions do not establish real-world sensitivity, specificity or clinical performance.
