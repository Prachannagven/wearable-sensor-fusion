#include "app/sensor_manager.h"
#include "app_config.h"
#include "thresholds.h"

static BusStatus i2c_read_register(void *ctx, uint8_t dev, uint8_t reg, uint8_t *data, size_t n)
{
    return i2c_read(ctx, dev, reg, data, n);
}

static BusStatus i2c_write_register(void *ctx, uint8_t dev, uint8_t reg, const uint8_t *data, size_t n)
{
    return i2c_write(ctx, dev, reg, data, n);
}

static BusStatus bmp_read_register(void *ctx, uint8_t dev, uint8_t reg, uint8_t *data, size_t n)
{
    (void)dev;
    return spi_command(ctx, reg | 0x80u, NULL, data, n);
}

static BusStatus bmp_write_register(void *ctx, uint8_t dev, uint8_t reg, const uint8_t *data, size_t n)
{
    (void)dev;
    if (n != 1u) return BUS_INVALID;
    return spi_command(ctx, reg & 0x7Fu, data, NULL, n);
}

void sensor_manager_init(SensorManager *s, const ClockRates *rates)
{
    rcc_enable(RCC_APB1ENR_I2C1EN | RCC_APB1ENR_SPI2EN | RCC_APB1ENR_USART3EN,
               RCC_APB2ENR_AFIOEN | RCC_APB2ENR_IOPAEN | RCC_APB2ENR_IOPBEN | RCC_APB2ENR_USART1EN);
    gpio_remap(AFIO_MAPR_I2C1_REMAP | AFIO_MAPR_USART1_REMAP | AFIO_MAPR_USART3_REMAP, 0u);
    s->i2c = (I2cBus){
        .regs = BOARD_I2C, .scl = {BOARD_I2C_PORT, BOARD_I2C_SCL},
        .sda = {BOARD_I2C_PORT, BOARD_I2C_SDA}, .peripheral_hz = rates->apb1,
        .baud = BOARD_I2C_HZ
    };
    s->i2c_init_status = i2c_init(&s->i2c);
    s->spi = (SpiBus){.regs = BOARD_SPI, .select = {BOARD_SPI_PORT, BOARD_BMP_CS}};
    gpio_write(s->spi.select, true);
    gpio_config(s->spi.select, GPIO_OUTPUT, GPIO_2MHZ, false);
    gpio_config((GpioPin){BOARD_SPI_PORT, BOARD_SPI_SCK}, GPIO_AF_OUTPUT, GPIO_10MHZ, false);
    gpio_config((GpioPin){BOARD_SPI_PORT, BOARD_SPI_MISO}, GPIO_PULL, GPIO_INPUT, true);
    gpio_config((GpioPin){BOARD_SPI_PORT, BOARD_SPI_MOSI}, GPIO_AF_OUTPUT, GPIO_10MHZ, false);
    s->spi_init_status = spi_init(&s->spi, rates->apb1, BOARD_BMP_SPI_HZ, 0u);

    gpio_config((GpioPin){BOARD_TELEMETRY_PORT, BOARD_TELEMETRY_TX}, GPIO_AF_OUTPUT, GPIO_2MHZ, false);
    gpio_config((GpioPin){BOARD_TELEMETRY_PORT, BOARD_TELEMETRY_RX}, GPIO_PULL, GPIO_INPUT, true);
    s->uart_status = uart_init(&s->telemetry, BOARD_TELEMETRY, rates->apb2, BOARD_TELEMETRY_BAUD);
    gpio_config((GpioPin){BOARD_GPS_PORT, BOARD_GPS_TX}, GPIO_AF_OUTPUT, GPIO_2MHZ, false);
    gpio_config((GpioPin){BOARD_GPS_PORT, BOARD_GPS_RX}, GPIO_PULL, GPIO_INPUT, true);
    s->gps_uart_status = uart_init(&s->gps_uart, BOARD_GPS, rates->apb1, BOARD_GPS_BAUD);

    RegisterIo i2c = {&s->i2c, i2c_read_register, i2c_write_register};
    s->imu = (Mpu6050){.io = i2c, .address = BOARD_MPU_ADDRESS};
    s->baro = (Bmp280){.io = {&s->spi, bmp_read_register, bmp_write_register}};
    s->ppg = (Max30100){.io = i2c, .address = BOARD_PPG_ADDRESS};
    s->oled = (Ssd1306){.io = i2c, .address = BOARD_OLED_ADDRESS, .sh1106 = APP_OLED_SH1106};
}

void sensor_gps_service(SensorManager *s, uint32_t now)
{
    uint8_t byte;
    for (unsigned i = 0; i < 64u && uart_read(&s->gps_uart, &byte); ++i) {
        (void)neo6m_feed(&s->gps, byte, now);
    }
    neo6m_expire(&s->gps, now, GPS_STALE_MS);
}
