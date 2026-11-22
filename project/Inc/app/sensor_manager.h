#ifndef APP_SENSOR_MANAGER_H
#define APP_SENSOR_MANAGER_H
#include "periph-drivers/i2c.h"
#include "periph-drivers/rcc.h"
#include "periph-drivers/spi.h"
#include "periph-drivers/uart.h"
#include "sensor-drivers/bmp280.h"
#include "sensor-drivers/max30100.h"
#include "sensor-drivers/mpu6050.h"
#include "sensor-drivers/neo6m.h"
#include "sensor-drivers/ssd1306.h"

typedef struct {
    I2cBus i2c;
    SpiBus spi;
    Uart telemetry, gps_uart;
    Mpu6050 imu;
    Bmp280 baro;
    Max30100 ppg;
    Neo6m gps;
    Ssd1306 oled;
    BusStatus i2c_init_status, spi_init_status, uart_status, gps_uart_status;
} SensorManager;
void sensor_manager_init(SensorManager *s, const ClockRates *rates);
void sensor_gps_service(SensorManager *s, uint32_t now);
#endif
