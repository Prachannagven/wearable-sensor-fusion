# Register configuration

| Block | Wearable settings |
| --- | --- |
| RCC, Flash and timers | 8 MHz HSE, PLL 168 MHz, AHB /1, APB1 /4, APB2 /2, Flash 5 WS. Report startup failure and derive bus timing from HSI fallback. SysTick ticks at 1 ms. TIM2 counts at 1 MHz. |
| SPI2 | 8-bit master, mode 0, APB1 /64, software NSS with PB12 as active-low select. Wait for the last bit before releasing CS. |
| MPU-9250 / MPU-9255 | WHO_AM_I 0x71 or 0x73 respectively. Disable host I2C, use ±8 g, ±500 °/s, DLPF code 4 and divider 9 for 100 Hz. Poll data-ready and burst read from 0x3B. |
| AK8963 | SLV4 reads WIA 0x48 and factory adjustment. Select 16-bit continuous 100 Hz mode. SLV0 reads ST1 through ST2 into the shadow registers. WAIT_FOR_ES aligns MPU data-ready with that shadow. Reject invalid status and auxiliary bus errors. |
| I2C3 | 400 kHz open drain. One-, two- and multi-byte sequences. GPIO clocks and STOP for recoverable stuck devices. |
| BMP280 | Verify 0x58 and load factory trim. Host triggers forced conversions and reads compensated pressure and temperature after completion. |
| MAX30100/102 | Verify 0x11 or 0x15. Red/IR conversions at 100 samples/s using variant-specific FIFO formats. Clear detected FIFO overflow. The MAX30100 uses 1600 µs and LED current codes 0x04. |
| SSD1306 | 128 × 64, horizontal addressing, charge pump, 1024-byte framebuffer, 32-byte runtime flush chunks. |
| UART | USART2 9600 and USART3 115200, both 8-N-1. Active receive and transmit queues are serviced by interrupts. |

[STM32F407 reference manual and errata](https://www.st.com/en/microcontrollers-microprocessors/stm32f407zg.html#documentation) · [TDK MPU-9250 register map](https://invensense.tdk.com/wp-content/uploads/2015/02/RM-MPU-9250A-00-v1.6.pdf)
