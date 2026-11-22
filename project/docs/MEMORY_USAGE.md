# STM32F103RB memory

The selected device provides 128 KiB Flash and 20 KiB SRAM. The pack startup reserves 2 KiB of stack and zero heap. The full system uses static storage for two UART queues, a motion window, a short fall-history ring and a compact OLED line buffer. The OLED driver renders at most 16 display bytes per transfer. GPS retains only one sentence and the latest fix.

Keil µVision 5.43 with Arm Compiler 6.24 reported the following linked sizes for the 8 MHz HSI configuration.

| Build mode | Flash | SRAM, including 2 KiB stack |
| --- | ---: | ---: |
| Blinky | 2,324 bytes | 2,172 bytes |
| Sensor test | 13,480 bytes | 3,668 bytes |
| Full system | 30,560 bytes | 6,180 bytes |

Flash is Code + RO-data + RW-data. SRAM is RW-data + ZI-data. Verify actual worst-case stack usage on hardware when enabling debugging or changing compiler settings. Inspect `Listings/wearable-f103.map` to check memory placement and size.
