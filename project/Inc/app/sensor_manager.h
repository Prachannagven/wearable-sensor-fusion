#ifndef SENSOR_MANAGER_H
#define SENSOR_MANAGER_H
#include "app/state_manager.h"
#include "sensor-drivers/ak8963.h"
#include "sensor-drivers/bmp280.h"
#include "sensor-drivers/max30100.h"
#include "sensor-drivers/neo6m.h"
#include "sensor-drivers/ssd1306.h"

typedef struct {
    I2C_Bus_t baro_bus, shared_bus;
    SPI_Bus_t imu_bus;
    UART_Port_t gps_uart;
    MPU9250_Handle_t mpu;
    AK8963_Handle_t mag;
    BMP280_Handle_t bmp;
    MAX3010X_Handle_t max;
    GPS_Handle_t gps;
    OLED_Handle_t oled;
    bool imu_ready, baro_ready, ppg_ready, gps_ready, oled_ready, baro_pending;
    bool ppg_clock_valid;
    bool mag_sample_seen;
    uint32_t ppg_last_ms, started_ms;
    Sensor_Status_t mag_status, oled_status;
} SensorManager_t;

typedef struct {
    Sensor_Status_t mpu, mag, bmp, max, gps, oled;
    uint8_t mpu_id, mag_id, bmp_id, max_id;
    uint32_t gps_sentences, gps_checksum_errors, imu_samples, baro_samples, ppg_samples;
    uint32_t ppg_ir, ppg_red;
} SensorDebug_t;

/* Named bench diagnostics for Keil Watch. */
extern volatile SensorDebug_t g_sensor_debug;
void SensorManager_Init(SensorManager_t *s);
bool SensorManager_Imu(SensorManager_t *s, StateManager_t *state);
void SensorManager_Baro(SensorManager_t *s, StateManager_t *state);
void SensorManager_Ppg(SensorManager_t *s, StateManager_t *state);
void SensorManager_Gps(SensorManager_t *s, StateManager_t *state, uint32_t now);
void SensorManager_SetHealth(const SensorManager_t *s, SystemState_t *snapshot);
#endif
