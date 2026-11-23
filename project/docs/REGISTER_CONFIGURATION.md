# Register configuration

| Block | Configuration used by the current firmware |
| --- | --- |
| RCC and SysTick | 8 MHz HSE, PLL to 168 MHz, APB1 42 MHz, APB2 84 MHz and 1 ms SysTick. |
| SPI2 | Eight-bit, full-duplex master, mode 0, software NSS, divider 64, GPIO-managed chip select. |
| MPU-9250 | `WHO_AM_I` register 0x75 must read 0x71. Write `USER_CTRL.I2C_IF_DIS` for SPI host access, including after reset. Wake, enable axes, configure gyro and accel DLPFs and ranges, and read 14 bytes starting at 0x3B. Signed accel, temperature and gyro words are big-endian. The optional interrupt status read clears the data-ready flag. |
| AK8963 | Select the MPU auxiliary I2C master and use SLV4 for bounded register operations at seven-bit address 0x0C. Verify WIA 0x48, read fuse-ROM sensitivity adjustment, then enter 16-bit 8 Hz continuous mode. Read ST2 after field bytes to release the data lock and check overflow. Native AK8963 axes are preserved. |
| BMP280 | I2C, normal mode, factory trim for pressure and temperature compensation, pressure baseline optional. |
| PPG and OLED | I2C3. The PPG driver uses variant-specific FIFO formats. The OLED driver emits SSD1306-compatible command and data streams. |

The firmware and hardware diagnostics use the MPU's +/-8 g and +/-500 degrees/s ranges with DLPF code 4 and sample-rate divider 9. SPI IMU DMA and a board interrupt pin are pending. Run auxiliary I2C diagnostics separately from time-critical acquisition until timing and axis alignment are measured.

[TDK MPU-9250 register map](https://invensense.tdk.com/wp-content/uploads/2015/02/MPU-9250-Register-Map1.pdf) · [TDK MPU-9250 product specification](https://invensense.tdk.com/wp-content/uploads/2015/02/PS-MPU-9250A-01-v1.1.pdf)
