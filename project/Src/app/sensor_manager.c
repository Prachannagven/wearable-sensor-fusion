#include "app/sensor_manager.h"
#include "app_config.h"
#include "board_config.h"
#include "thresholds.h"

volatile SensorDebug_t g_sensor_debug;
#define SENSOR_BUS_TIMEOUT_MS 2U

void SensorManager_Init(SensorManager_t *s) {
    uint8_t id = 0U;
    const SPI_BusCfg_t spi = {BOARD_IMU_SPI, BOARD_IMU_SPI_BAUD, SENSOR_BUS_TIMEOUT_MS, 0U};
    const MPU9250_Config_t mpu = {MPU_ACCEL_8G, MPU_GYRO_500DPS, MPU_DLPF_20HZ, 9U, true};

    const I2C_BusCfg_t shared = {BOARD_PPG_DISPLAY_I2C, 400000U, SENSOR_BUS_TIMEOUT_MS};
    const BMP280_Config_t bmp = {BMP280_MODE_SLEEP, BMP280_OSRS_X2, BMP280_OSRS_X4,
                                  BMP280_FILTER_X4, BMP280_STANDBY_62_5MS};
    MAX3010X_Config_t max = {MAX_VARIANT_30100, MAX_MODE_SPO2, 0x04U, 0x04U,
                            MAX_SR_100HZ, MAX_PW_411US, MAX_ADC_4096NA, MAX_AVG_1, false};

    g_sensor_debug.mpu = SENSOR_ERR_BUS;
    g_sensor_debug.mag = SENSOR_ERR_NOT_READY;
    if (SPI_Bus_Init(&s->imu_bus, &spi) == DRV_OK) {
        g_sensor_debug.mpu = MPU_Init(&s->mpu, &s->imu_bus, BOARD_IMU_CS_GPIO, BOARD_IMU_CS_PIN, &mpu);
        if (s->mpu.bus != NULL) (void)MPU_WhoAmI(&s->mpu, &id);
        g_sensor_debug.mpu_id = id;
        s->imu_ready = g_sensor_debug.mpu == SENSOR_OK;
        if (s->imu_ready) g_sensor_debug.mag = AK8963_Init(&s->mag, &s->mpu);
        g_sensor_debug.mag_id = s->mag.who_am_i;
    }
    const bool shared_ready = I2C_Bus_Init(&s->shared_bus, &shared) == DRV_OK;
    I2C_Bus_t *baro_bus = &s->shared_bus;
    bool baro_bus_ready = shared_ready;
#if BOARD_BAROMETER_SEPARATE_BUS
    const I2C_BusCfg_t baro = {BOARD_BAROMETER_I2C, 400000U, SENSOR_BUS_TIMEOUT_MS};
    baro_bus = &s->baro_bus;
    baro_bus_ready = I2C_Bus_Init(baro_bus, &baro) == DRV_OK;
#endif
    g_sensor_debug.bmp = SENSOR_ERR_BUS;
    if (baro_bus_ready) {
        g_sensor_debug.bmp = BMP280_Init(&s->bmp, baro_bus, BMP280_I2C_ADDR_LOW, &bmp);
        if (g_sensor_debug.bmp != SENSOR_OK)
            g_sensor_debug.bmp = BMP280_Init(&s->bmp, baro_bus, BMP280_I2C_ADDR_HIGH, &bmp);
        id = 0U;
        (void)BMP280_ReadChipID(&s->bmp, &id);
        g_sensor_debug.bmp_id = id;
        s->baro_ready = g_sensor_debug.bmp == SENSOR_OK;

    }
    g_sensor_debug.max = g_sensor_debug.oled = SENSOR_ERR_BUS;
    if (shared_ready) {
        g_sensor_debug.oled = OLED_Init(&s->oled, &s->shared_bus, OLED_I2C_ADDR_3C, NULL, 0U);
        if (g_sensor_debug.oled != SENSOR_OK)
            g_sensor_debug.oled = OLED_Init(&s->oled, &s->shared_bus, OLED_I2C_ADDR_3D, NULL, 0U);
        s->oled_ready = g_sensor_debug.oled == SENSOR_OK;
        g_sensor_debug.max = MAX_Init(&s->max, &s->shared_bus, &max);
        if (g_sensor_debug.max == SENSOR_ERR_ID) {
            max.variant = MAX_VARIANT_30102;
            max.red_led_pa = max.ir_led_pa = 0x1FU;
            g_sensor_debug.max = MAX_Init(&s->max, &s->shared_bus, &max);
        }
        id = 0U;
        (void)MAX_ReadPartID(&s->max, &id);
        g_sensor_debug.max_id = id;
        s->ppg_ready = g_sensor_debug.max == SENSOR_OK;
    }
    const UART_PortCfg_t gps = {BOARD_GPS_UART, 9600U, 0U, 10U};
    g_sensor_debug.gps = SENSOR_ERR_BUS;
    if (UART_Port_Init(&s->gps_uart, &gps) == DRV_OK)
        g_sensor_debug.gps = GPS_Init(&s->gps, &s->gps_uart, NULL, 0U);
    s->gps_ready = g_sensor_debug.gps == SENSOR_OK;
    if (s->gps_ready) NVIC_EnableIRQ(USART2_IRQn);
    s->mag_status = g_sensor_debug.mag;
    s->oled_status = g_sensor_debug.oled;
    s->started_ms = GetTick_ms();
}

bool SensorManager_Imu(SensorManager_t *s, StateManager_t *state) {
    if (!s->imu_ready) {
        state->state.imu_status = g_sensor_debug.mpu;
        return false;
    }
    bool ready = false;
    Sensor_Status_t status = MPU_DataReady(&s->mpu, &ready);
    if (status == SENSOR_OK && !ready) return false;
    if (status == SENSOR_OK) status = MPU_ReadRaw_Blocking(&s->mpu);
    if (status == SENSOR_OK) status = MPU_CheckRanges(&s->mpu);
    state->state.imu_status = status;
    if (status != SENSOR_OK) return false;
    MPU_ParseRawToSI(&s->mpu, GetTick_ms());
    if (s->mag.initialized) {
        s->mag_status = AK8963_ReadSample(&s->mag);
        if (s->mag_status == SENSOR_OK) s->mag_sample_seen = true;
    }
    ++g_sensor_debug.imu_samples;
#if APP_MODE == APP_MODE_FULL_SYSTEM
    StateManager_Imu(state, &s->mpu.data);
#endif
    return true;
}

void SensorManager_Baro(SensorManager_t *s, StateManager_t *state) {
    Sensor_Status_t status = g_sensor_debug.bmp;
    if (s->baro_ready && s->baro_pending) {
        bool busy;
        status = BMP280_IsMeasuring(&s->bmp, &busy);
        if (status == SENSOR_OK && busy) return;
        if (status == SENSOR_OK) status = BMP280_ReadPressureTemperature(&s->bmp);
        if (status == SENSOR_OK) {
            ++g_sensor_debug.baro_samples;
#if APP_MODE == APP_MODE_FULL_SYSTEM
            StateManager_Barometer(state, &s->bmp.data);
#endif
        }
        s->baro_pending = false;
    }
    if (s->baro_ready && status == SENSOR_OK) {
        status = BMP280_TriggerForcedMeasurement(&s->bmp);
        s->baro_pending = status == SENSOR_OK;
    }
    state->state.barometer_status = status;
}

void SensorManager_Ppg(SensorManager_t *s, StateManager_t *state) {
    if (!s->ppg_ready) {
        state->state.ppg_status = g_sensor_debug.max;
        return;
    }
    PPG_Data_t samples[4];
    uint8_t count = 0U;
    const uint32_t before = s->max.fifo_overflows;
    const Sensor_Status_t status = MAX_ReadFIFOBatch(&s->max, samples, 4U, &count);
    if (status != SENSOR_ERR_NOT_READY || s->max.fifo_overflows != before)
        state->state.ppg_status = status;
    state->state.ppg_overflows = s->max.fifo_overflows;
    if (s->max.fifo_overflows != before) {
        s->ppg_clock_valid = false;
#if APP_MODE == APP_MODE_FULL_SYSTEM
        StateManager_Ppg(state, &(PPG_Data_t){0}, false);
#endif
    }
    if (status != SENSOR_OK) return;
    const uint32_t now = GetTick_ms();
    g_sensor_debug.ppg_ir = samples[count - 1U].ir;
    g_sensor_debug.ppg_red = samples[count - 1U].red;
    if (!s->ppg_clock_valid || now - s->ppg_last_ms > PPG_STREAM_STALE_MS)
        s->ppg_last_ms = now - APP_PPG_PERIOD_MS * count;
    for (uint8_t i = 0U; i < count; ++i) {
        uint32_t sample_ms = s->ppg_last_ms + APP_PPG_PERIOD_MS;
        if ((int32_t)(sample_ms - now) > 0) sample_ms = now;
        s->ppg_last_ms = sample_ms;
        samples[i].timestamp_ms = sample_ms;
        const bool contact = MAX_CheckFingerContact(&s->max, samples[i].ir);
        ++g_sensor_debug.ppg_samples;
#if APP_MODE == APP_MODE_FULL_SYSTEM
        StateManager_Ppg(state, &samples[i], contact);
#else
        (void)contact;
#endif
    }
    s->ppg_clock_valid = true;
}

void SensorManager_Gps(SensorManager_t *s, StateManager_t *state, uint32_t now) {
    if (!s->gps_ready) {
        state->state.gps_status = g_sensor_debug.gps;
        return;
    }
    GPS_ProcessBuffer(&s->gps, now);
    GPS_GetLatestData(&s->gps, &state->state.gps);
    state->state.gps_status = s->gps.sentences_parsed != 0U &&
                              now - s->gps.last_sentence_ms <= GPS_STALE_MS ? SENSOR_OK : SENSOR_ERR_NOT_READY;
    g_sensor_debug.gps_sentences = s->gps.sentences_parsed;
    g_sensor_debug.gps_checksum_errors = s->gps.checksum_errors;
}

static SensorHealth_t sensor_health(bool online, Sensor_Status_t status, bool has_reading) {
    if (!online || (status != SENSOR_OK && status != SENSOR_BUSY && status != SENSOR_ERR_NOT_READY))
        return SENSOR_HEALTH_FAULT;
    return has_reading ? SENSOR_HEALTH_READY : SENSOR_HEALTH_WAITING;
}

void SensorManager_SetHealth(const SensorManager_t *s, SystemState_t *snapshot) {
    const uint32_t now = snapshot->timestamp_ms;
    const uint32_t uptime = now - s->started_ms;
    const bool imu_data = s->mpu.data.valid && now - s->mpu.data.timestamp_ms <= IMU_STALE_MS;
    const bool baro_recent = now - s->bmp.data.timestamp_ms <= BARO_STALE_MS;
    const bool baro_data = s->bmp.data.valid && baro_recent;
    const bool ppg_data = s->ppg_clock_valid && now - s->ppg_last_ms <= PPG_STREAM_STALE_MS;
    const bool ppg_recovering = snapshot->ppg_status == SENSOR_ERR_NOT_READY &&
                                now - s->ppg_last_ms <= PPG_STREAM_STALE_MS;
    const bool gps_data = snapshot->gps_status == SENSOR_OK;
    SensorHealth_t *health = snapshot->sensor_health;
    health[SENSOR_SLOT_IMU] = sensor_health(s->imu_ready && (imu_data || uptime <= IMU_STALE_MS),
                                          snapshot->imu_status, imu_data && snapshot->orientation.valid);
    health[SENSOR_SLOT_MAG] = sensor_health(s->mag.initialized && health[SENSOR_SLOT_IMU] != SENSOR_HEALTH_FAULT,
        s->mag_status, s->mag_sample_seen && now - s->mpu.data.mag_timestamp_ms <= MAG_STREAM_STALE_MS);
    health[SENSOR_SLOT_BARO] = sensor_health(s->baro_ready &&
        (baro_recent || snapshot->barometer_status == SENSOR_ERR_NOT_READY || uptime <= BARO_STALE_MS),
                                           snapshot->barometer_status, baro_data);
    health[SENSOR_SLOT_PPG] = sensor_health(s->ppg_ready &&
        (ppg_data || ppg_recovering || uptime <= PPG_STREAM_STALE_MS),
                                          snapshot->ppg_status, ppg_data && snapshot->heart_rate.valid);
    health[SENSOR_SLOT_GPS] = sensor_health(s->gps_ready && (gps_data || uptime <= GPS_STALE_MS),
                                          snapshot->gps_status, gps_data && snapshot->gps.fix_valid);
    health[SENSOR_SLOT_OLED] = sensor_health(s->oled_ready, s->oled_status, s->oled_status == SENSOR_OK);
}
