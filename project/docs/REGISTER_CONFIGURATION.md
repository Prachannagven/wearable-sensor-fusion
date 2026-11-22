# Register-level bring-up

| Block | Inspect in Keil | Default expected configuration |
| --- | --- | --- |
| RCC/Flash | `RCC.CR`, `RCC.CFGR`, APB enable registers, `FLASH.ACR` | HSI ready and selected, 8 MHz on AHB and both APBs, HSE/PLL disabled. The optional verified 8 MHz HSE ×9 configuration uses two Flash wait states and APB1 ÷2. |
| GPIO/AFIO | GPIOA/B `CRL`, `CRH`, `ODR`, AFIO `MAPR` | I²C pins alternate open drain, SPI/UART outputs alternate push-pull, inputs pulled up, PB12 output high between SPI transactions, default peripheral mappings and SWD available. |
| I²C1 | `CR1`, `CR2`, `CCR`, `TRISE`, `SR1`, `SR2` | At 8 MHz APB1, `CR2.FREQ=8`, `CCR=46` and `TRISE=9`. Repeated START between writing the register address and reading the data. |
| SPI2 | `CR1`, `SR` | Master, CPOL=CPHA=0, 8-bit, software NSS and APB1 ÷8 at HSI. Check that `BSY` clears before CS rises. |
| USART1 | `BRR`, `CR1`, `SR` | 115200 baud, `BRR=69` at 8 MHz, 8N1, RX interrupt and transmit interrupt while queued. |
| USART3 | `BRR`, `CR1`, `SR` | 9600 baud, `BRR=833` at 8 MHz, 8N1, RX interrupt. |
| TIM2 | `PSC`, `ARR`, `CNT`, `DIER`, `SR` | `PSC=7`, `ARR=999` at 8 MHz. Update interrupt advances uptime every millisecond. |

The STM32F103 I²C driver has separate one-byte, two-byte and longer receive endings. It masks interrupts only around timing-sensitive ADDR/ACK/STOP and data-register sequences, per ES096. Bus-error and START-timeout recovery resets the controller; stuck BUSY recovery pulses SCL when a slave holds SDA and then drives SDA/SCL transitions in GPIO open-drain mode before restoring AF and toggling SWRST. Recovery assumes a single bus master. The standard-mode driver accepts 100 kHz. This board defaults to approximately 87 kHz to avoid the ES096 repeated-START setup-time limitation above 88 kHz.

Avoid repeatedly reading I²C `SR1` then `SR2` or UART/SPI `DR` in a debugger during live transactions. Those reads can consume hardware events.

References: [ST RM0008](https://www.st.com/resource/en/reference_manual/rm0008-stm32f101xx-stm32f102xx-stm32f103xx-stm32f105xx-and-stm32f107xx-advanced-armbased-32bit-mcus-stmicroelectronics.pdf), [ES096 errata](https://www.st.com/resource/en/errata_sheet/es096-stm32f101x8b-stm32f102x8b-and-stm32f103x8b-mediumdensity-device-limitations-stmicroelectronics.pdf), [ST AN2824](https://www.st.com/resource/en/application_note/an2824-stm32f10xxx-ic-optimized-examples-stmicroelectronics.pdf).
