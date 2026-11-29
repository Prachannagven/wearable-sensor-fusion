#include "mpu9250_registers.h"
#include "periph-drivers/gpio.h"
#include <math.h>
#include <string.h>

#define MPU_REG_SELF_TEST_X_GYRO   0x00U
#define MPU_REG_SELF_TEST_X_ACCEL  0x0DU
#define MPU_REG_SMPLRT_DIV         0x19U
#define MPU_REG_CONFIG             0x1AU
#define MPU_REG_GYRO_CONFIG        0x1BU
#define MPU_REG_ACCEL_CONFIG       0x1CU
#define MPU_REG_ACCEL_CONFIG2      0x1DU
#define MPU_REG_INT_PIN_CFG        0x37U
#define MPU_REG_INT_ENABLE         0x38U
#define MPU_REG_ACCEL_XOUT_H       0x3BU
#define MPU_REG_PWR_MGMT_1         0x6BU
#define MPU_REG_WHO_AM_I           0x75U

#define MPU_REG_INT_STATUS         0x3AU
#define MPU_REG_PWR_MGMT_2         0x6CU
#define MPU9250_BURST_LEN          14U

#define DEG_TO_RAD_F               0.017453292519943295f

static Sensor_Status_t drv_to_sensor_status(Drv_Status_t st) {
    if (st == DRV_OK) return SENSOR_OK;
    if (st == DRV_TIMEOUT) return SENSOR_ERR_TIMEOUT;
    if (st == DRV_BUSY) return SENSOR_BUSY;
    if (st == DRV_PARAM) return SENSOR_ERR_PARAM;
    return SENSOR_ERR_BUS;
}

Sensor_Status_t MPU9250_WriteRegister(MPU9250_Handle_t *dev, uint8_t reg, uint8_t value) {
    if (dev == NULL) return SENSOR_ERR_PARAM;
    const uint8_t tx[] = {reg, value};
    return drv_to_sensor_status(SPI_TransferSelected_Blocking(dev->bus, dev->cs_port, dev->cs_pin,
                                                           tx, NULL, sizeof(tx)));
}

Sensor_Status_t MPU9250_ReadRegisters(MPU9250_Handle_t *dev, uint8_t reg, uint8_t *buf, uint16_t len) {
    if (dev == NULL || buf == NULL || len == 0U || len > MPU9250_BURST_LEN) return SENSOR_ERR_PARAM;
    uint8_t tx[1U + MPU9250_BURST_LEN] = {(uint8_t)(reg | 0x80U)};
    uint8_t rx[sizeof(tx)];
    Sensor_Status_t st = drv_to_sensor_status(SPI_TransferSelected_Blocking(dev->bus, dev->cs_port,
                                             dev->cs_pin, tx, rx, (uint16_t)(len + 1U)));
    if (st == SENSOR_OK) memcpy(buf, &rx[1], len);
    return st;
}

static void mpu_unpack_14bytes(MPU9250_Handle_t *dev, const uint8_t *buf) {
    dev->raw.accel.x = (int16_t)((uint16_t)buf[0]  << 8 | buf[1]);
    dev->raw.accel.y = (int16_t)((uint16_t)buf[2]  << 8 | buf[3]);
    dev->raw.accel.z = (int16_t)((uint16_t)buf[4]  << 8 | buf[5]);
    dev->raw.temp    = (int16_t)((uint16_t)buf[6]  << 8 | buf[7]);
    dev->raw.gyro.x  = (int16_t)((uint16_t)buf[8]  << 8 | buf[9]);
    dev->raw.gyro.y  = (int16_t)((uint16_t)buf[10] << 8 | buf[11]);
    dev->raw.gyro.z  = (int16_t)((uint16_t)buf[12] << 8 | buf[13]);
}

Sensor_Status_t MPU_Init(MPU9250_Handle_t *dev, SPI_Bus_t *bus, GPIO_TypeDef *cs_port,
                        uint16_t cs_pin, const MPU9250_Config_t *cfg) {
    if (dev == NULL || bus == NULL || bus->instance == NULL || cs_port == NULL || cfg == NULL ||
        cs_pin == 0U || (cs_pin & (cs_pin - 1U)) != 0U ||
        (unsigned)cfg->accel_range > MPU_ACCEL_16G ||
        (unsigned)cfg->gyro_range > MPU_GYRO_2000DPS ||
        (unsigned)cfg->dlpf_cfg > MPU_DLPF_5HZ) return SENSOR_ERR_PARAM;

    memset(dev, 0, sizeof(*dev));
    dev->bus = bus;
    dev->cs_port = cs_port;
    dev->cs_pin = cs_pin;
    dev->config = *cfg;
    dev->calib.accel_scale.x = 1.0f;
    dev->calib.accel_scale.y = 1.0f;
    dev->calib.accel_scale.z = 1.0f;
    dev->calib.g_ref.z = 1.0f;

    /* Preload the output latch with CS high before enabling the output. */
    GPIO_PinCfg_t cs = {cs_port, cs_pin, GPIO_MODE_OUTPUT, GPIO_OTYPE_PP,
                       GPIO_SPEED_HIGH, GPIO_NOPULL, 0U, GPIO_EXTI_NONE};
    GPIO_EnablePortClock(cs_port);
    (void)RCC->AHB1ENR;
    GPIO_WritePin(cs_port, cs_pin, GPIO_PIN_SET);
    Sensor_Status_t st = drv_to_sensor_status(GPIO_InitPin(&cs));
    if (st != SENSOR_OK) return st;

    Delay_ms(100U);
    st = MPU9250_WriteRegister(dev, MPU9250_REG_USER_CTRL, MPU9250_I2C_IF_DIS);
    if (st != SENSOR_OK) return st;
    uint8_t who = 0U;
    st = MPU_WhoAmI(dev, &who);
    if (st != SENSOR_OK) return st;
    /* The MPU-9255 exposes the same SPI registers used by this driver. */
    if (who != MPU9250_WHO_AM_I && who != MPU9255_WHO_AM_I) return SENSOR_ERR_ID;

    st = MPU_Reset(dev);
    if (st != SENSOR_OK) return st;
    st = MPU9250_WriteRegister(dev, MPU_REG_PWR_MGMT_1, 0x01U);
    if (st != SENSOR_OK) return st;
    Delay_ms(10U);
    st = MPU9250_WriteRegister(dev, MPU_REG_PWR_MGMT_2, 0x00U);
    if (st != SENSOR_OK) return st;
    st = MPU_SetDLPF(dev, cfg->dlpf_cfg);
    if (st != SENSOR_OK) return st;
    st = MPU_SetSampleRate(dev, cfg->sample_rate_div);
    if (st != SENSOR_OK) return st;
    st = MPU_SetAccelRange(dev, cfg->accel_range);
    if (st != SENSOR_OK) return st;
    st = MPU_SetGyroRange(dev, cfg->gyro_range);
    if (st != SENSOR_OK) return st;
    return MPU_EnableDataReadyINT(dev, cfg->enable_drdy_int);
}

Sensor_Status_t MPU_Reset(MPU9250_Handle_t *dev) {
    if (dev == NULL) return SENSOR_ERR_PARAM;
    Sensor_Status_t st = MPU9250_WriteRegister(dev, MPU_REG_PWR_MGMT_1, 0x80U);
    if (st != SENSOR_OK) return st;
    Delay_ms(100U);
    dev->data.valid = false;
    dev->data.mag_valid = false;
    dev->data_ready = false;
    return MPU9250_WriteRegister(dev, MPU9250_REG_USER_CTRL, MPU9250_I2C_IF_DIS);
}

Sensor_Status_t MPU_WhoAmI(MPU9250_Handle_t *dev, uint8_t *who_am_i) {
    if (dev == NULL || who_am_i == NULL) return SENSOR_ERR_PARAM;
    return MPU9250_ReadRegisters(dev, MPU_REG_WHO_AM_I, who_am_i, 1U);
}

Sensor_Status_t MPU_SetAccelRange(MPU9250_Handle_t *dev, MPU_AccelRange_t range) {
    if (dev == NULL || (unsigned)range > MPU_ACCEL_16G) return SENSOR_ERR_PARAM;
    Sensor_Status_t st = MPU9250_WriteRegister(dev, MPU_REG_ACCEL_CONFIG, (uint8_t)((uint8_t)range << 3));
    if (st != SENSOR_OK) return st;
    dev->config.accel_range = range;
    switch (range) {
        case MPU_ACCEL_2G:  dev->accel_lsb_per_g = 16384.0f; break;
        case MPU_ACCEL_4G:  dev->accel_lsb_per_g = 8192.0f;  break;
        case MPU_ACCEL_8G:  dev->accel_lsb_per_g = 4096.0f;  break;
        case MPU_ACCEL_16G: dev->accel_lsb_per_g = 2048.0f;  break;
        default:            dev->accel_lsb_per_g = 4096.0f;  break;
    }
    return SENSOR_OK;
}

Sensor_Status_t MPU_SetGyroRange(MPU9250_Handle_t *dev, MPU_GyroRange_t range) {
    if (dev == NULL || (unsigned)range > MPU_GYRO_2000DPS) return SENSOR_ERR_PARAM;
    Sensor_Status_t st = MPU9250_WriteRegister(dev, MPU_REG_GYRO_CONFIG, (uint8_t)((uint8_t)range << 3));
    if (st != SENSOR_OK) return st;
    dev->config.gyro_range = range;
    switch (range) {
        case MPU_GYRO_250DPS:  dev->gyro_lsb_per_dps = 131.0f; break;
        case MPU_GYRO_500DPS:  dev->gyro_lsb_per_dps = 65.5f;  break;
        case MPU_GYRO_1000DPS: dev->gyro_lsb_per_dps = 32.8f;  break;
        case MPU_GYRO_2000DPS: dev->gyro_lsb_per_dps = 16.4f;  break;
        default:               dev->gyro_lsb_per_dps = 65.5f;  break;
    }
    return SENSOR_OK;
}

Sensor_Status_t MPU_CheckRanges(MPU9250_Handle_t *dev) {
    uint8_t ranges[2];
    Sensor_Status_t status = MPU9250_ReadRegisters(dev, MPU_REG_GYRO_CONFIG, ranges, sizeof(ranges));
    if (status != SENSOR_OK) return status;

    const bool gyro_changed = ((ranges[0] >> 3) & 3U) != (unsigned)dev->config.gyro_range;
    const bool accel_changed = ((ranges[1] >> 3) & 3U) != (unsigned)dev->config.accel_range;
    if (gyro_changed) status = MPU_SetGyroRange(dev, dev->config.gyro_range);
    if (status == SENSOR_OK && accel_changed) status = MPU_SetAccelRange(dev, dev->config.accel_range);
    if (status == SENSOR_OK && (gyro_changed || accel_changed)) return SENSOR_ERR_NOT_READY;
    return status;
}

Sensor_Status_t MPU_SetDLPF(MPU9250_Handle_t *dev, MPU_DLPF_t dlpf) {
    if (dev == NULL || (unsigned)dlpf > MPU_DLPF_5HZ) return SENSOR_ERR_PARAM;
    uint8_t v = (uint8_t)dlpf & 0x07U;
    Sensor_Status_t st = MPU9250_WriteRegister(dev, MPU_REG_CONFIG, v);
    if (st != SENSOR_OK) return st;
    st = MPU9250_WriteRegister(dev, MPU_REG_ACCEL_CONFIG2, v);
    if (st == SENSOR_OK) dev->config.dlpf_cfg = dlpf;
    return st;
}

Sensor_Status_t MPU_SetSampleRate(MPU9250_Handle_t *dev, uint8_t div) {
    if (dev == NULL) return SENSOR_ERR_PARAM;
    Sensor_Status_t st = MPU9250_WriteRegister(dev, MPU_REG_SMPLRT_DIV, div);
    if (st == SENSOR_OK) dev->config.sample_rate_div = div;
    return st;
}

Sensor_Status_t MPU_EnableDataReadyINT(MPU9250_Handle_t *dev, bool enable) {
    if (dev == NULL) return SENSOR_ERR_PARAM;
    Sensor_Status_t st = MPU9250_WriteRegister(dev, MPU_REG_INT_PIN_CFG, 0x20U);
    if (st != SENSOR_OK) return st;
    st = MPU9250_WriteRegister(dev, MPU_REG_INT_ENABLE, enable ? 0x01U : 0x00U);
    if (st == SENSOR_OK) dev->config.enable_drdy_int = enable;
    return st;
}

Sensor_Status_t MPU_SetPowerMode(MPU9250_Handle_t *dev, MPU_PowerMode_t mode) {
    if (dev == NULL) return SENSOR_ERR_PARAM;
    uint8_t pwr1 = 0x01U;
    if (mode == MPU_PWR_SLEEP) pwr1 = 0x41U;
    else if (mode == MPU_PWR_CYCLE) pwr1 = 0x21U;
    return MPU9250_WriteRegister(dev, MPU_REG_PWR_MGMT_1, pwr1);
}

Sensor_Status_t MPU_CalibrateGyroStatic(MPU9250_Handle_t *dev, uint16_t num_samples) {
    if (dev == NULL || num_samples == 0U) return SENSOR_ERR_PARAM;
    double sx = 0.0, sy = 0.0, sz = 0.0;
    for (uint16_t i = 0U; i < num_samples; i++) {
        Sensor_Status_t st = MPU_ReadRaw_Blocking(dev);
        if (st != SENSOR_OK) return st;
        sx += (double)dev->raw.gyro.x / (double)dev->gyro_lsb_per_dps;
        sy += (double)dev->raw.gyro.y / (double)dev->gyro_lsb_per_dps;
        sz += (double)dev->raw.gyro.z / (double)dev->gyro_lsb_per_dps;
        Delay_ms(10U);
    }
    dev->calib.gyro_bias_dps.x = (float)(sx / (double)num_samples);
    dev->calib.gyro_bias_dps.y = (float)(sy / (double)num_samples);
    dev->calib.gyro_bias_dps.z = (float)(sz / (double)num_samples);
    dev->calib.is_calibrated   = true;
    return SENSOR_OK;
}

Sensor_Status_t MPU_RecordUprightReference(MPU9250_Handle_t *dev, uint16_t num_samples) {
    if (dev == NULL || num_samples == 0U) return SENSOR_ERR_PARAM;
    double sx = 0.0, sy = 0.0, sz = 0.0;
    for (uint16_t i = 0U; i < num_samples; i++) {
        Sensor_Status_t st = MPU_ReadRaw_Blocking(dev);
        if (st != SENSOR_OK) return st;
        sx += (double)dev->raw.accel.x / (double)dev->accel_lsb_per_g;
        sy += (double)dev->raw.accel.y / (double)dev->accel_lsb_per_g;
        sz += (double)dev->raw.accel.z / (double)dev->accel_lsb_per_g;
        Delay_ms(10U);
    }
    float gx = (float)(sx / (double)num_samples);
    float gy = (float)(sy / (double)num_samples);
    float gz = (float)(sz / (double)num_samples);
    float norm = sqrtf(gx * gx + gy * gy + gz * gz);
    if (norm > 1e-4f) {
        dev->calib.g_ref.x = gx / norm;
        dev->calib.g_ref.y = gy / norm;
        dev->calib.g_ref.z = gz / norm;
    }
    return SENSOR_OK;
}

void MPU_SetManualOffsets(MPU9250_Handle_t *dev, Vec3f_t gyro_bias_dps, Vec3f_t accel_bias_g) {
    if (dev == NULL) return;
    dev->calib.gyro_bias_dps = gyro_bias_dps;
    dev->calib.accel_bias_g  = accel_bias_g;
    dev->calib.is_calibrated = true;
}

Sensor_Status_t MPU_SelfTest(MPU9250_Handle_t *dev, float *accel_dev_pct, float *gyro_dev_pct) {
    if (dev == NULL || accel_dev_pct == NULL || gyro_dev_pct == NULL) return SENSOR_ERR_PARAM;
    MPU9250_Config_t saved = dev->config;
    Sensor_Status_t st = MPU_SetAccelRange(dev, MPU_ACCEL_2G);
    if (st != SENSOR_OK) return st;
    st = MPU_SetGyroRange(dev, MPU_GYRO_250DPS);
    if (st != SENSOR_OK) return st;

    float a_norm[3] = {0}, g_norm[3] = {0}, a_st[3] = {0}, g_st[3] = {0};
    const uint16_t N = 50U;
    for (uint16_t i = 0; i < N; i++) {
        st = MPU_ReadRaw_Blocking(dev);
        if (st != SENSOR_OK) return st;
        a_norm[0] += dev->raw.accel.x; a_norm[1] += dev->raw.accel.y; a_norm[2] += dev->raw.accel.z;
        g_norm[0] += dev->raw.gyro.x;  g_norm[1] += dev->raw.gyro.y;  g_norm[2] += dev->raw.gyro.z;
        Delay_ms(2U);
    }
    (void)MPU9250_WriteRegister(dev, MPU_REG_ACCEL_CONFIG, 0xE0U);
    (void)MPU9250_WriteRegister(dev, MPU_REG_GYRO_CONFIG,  0xE0U);
    Delay_ms(25U);
    for (uint16_t i = 0; i < N; i++) {
        st = MPU_ReadRaw_Blocking(dev);
        if (st != SENSOR_OK) return st;
        a_st[0] += dev->raw.accel.x; a_st[1] += dev->raw.accel.y; a_st[2] += dev->raw.accel.z;
        g_st[0] += dev->raw.gyro.x;  g_st[1] += dev->raw.gyro.y;  g_st[2] += dev->raw.gyro.z;
        Delay_ms(2U);
    }
    uint8_t st_g[3] = {0}, st_a[3] = {0};
    (void)MPU9250_ReadRegisters(dev, MPU_REG_SELF_TEST_X_GYRO,  st_g, 3U);
    (void)MPU9250_ReadRegisters(dev, MPU_REG_SELF_TEST_X_ACCEL, st_a, 3U);
    for (int i = 0; i < 3; i++) {
        float ft_a = 2620.0f * powf(1.01f, (float)st_a[i] - 1.0f);
        float ft_g = 2620.0f * powf(1.01f, (float)st_g[i] - 1.0f);
        accel_dev_pct[i] = (ft_a > 1e-3f) ? (100.0f * (((a_st[i] - a_norm[i]) / (float)N) - ft_a) / ft_a) : 0.0f;
        gyro_dev_pct[i]  = (ft_g > 1e-3f) ? (100.0f * (((g_st[i] - g_norm[i]) / (float)N) - ft_g) / ft_g) : 0.0f;
    }
    (void)MPU_SetAccelRange(dev, saved.accel_range);
    (void)MPU_SetGyroRange(dev, saved.gyro_range);
    return SENSOR_OK;
}

Sensor_Status_t MPU_DataReady(MPU9250_Handle_t *dev, bool *ready) {
    if (ready == NULL) return SENSOR_ERR_PARAM;
    *ready = false;
    uint8_t status;
    Sensor_Status_t st = MPU9250_ReadRegisters(dev, MPU_REG_INT_STATUS, &status, 1U);
    if (st == SENSOR_OK) *ready = (status & 0x01U) != 0U;
    return st;
}

Sensor_Status_t MPU_ReadRaw_Blocking(MPU9250_Handle_t *dev) {
    if (dev == NULL) return SENSOR_ERR_PARAM;
    dev->data_ready = false;
    dev->data.valid = false;
    uint8_t buf[MPU9250_BURST_LEN];
    Sensor_Status_t st = MPU9250_ReadRegisters(dev, MPU_REG_ACCEL_XOUT_H, buf, MPU9250_BURST_LEN);
    if (st != SENSOR_OK) return st;
    mpu_unpack_14bytes(dev, buf);
    dev->data_ready = true;
    return SENSOR_OK;
}

void MPU_EXTI_Callback(MPU9250_Handle_t *dev) {
    if (dev == NULL) return;
    dev->int_flag = true;
}

void MPU_ParseRawToSI(MPU9250_Handle_t *dev, uint32_t timestamp_ms) {
    if (dev == NULL || !dev->data_ready || dev->accel_lsb_per_g <= 0.0f || dev->gyro_lsb_per_dps <= 0.0f) return;
    dev->data.accel_g.x = (((float)dev->raw.accel.x / dev->accel_lsb_per_g) - dev->calib.accel_bias_g.x) * dev->calib.accel_scale.x;
    dev->data.accel_g.y = (((float)dev->raw.accel.y / dev->accel_lsb_per_g) - dev->calib.accel_bias_g.y) * dev->calib.accel_scale.y;
    dev->data.accel_g.z = (((float)dev->raw.accel.z / dev->accel_lsb_per_g) - dev->calib.accel_bias_g.z) * dev->calib.accel_scale.z;

    dev->data.gyro_dps.x = ((float)dev->raw.gyro.x / dev->gyro_lsb_per_dps) - dev->calib.gyro_bias_dps.x;
    dev->data.gyro_dps.y = ((float)dev->raw.gyro.y / dev->gyro_lsb_per_dps) - dev->calib.gyro_bias_dps.y;
    dev->data.gyro_dps.z = ((float)dev->raw.gyro.z / dev->gyro_lsb_per_dps) - dev->calib.gyro_bias_dps.z;

    dev->data.gyro_rads.x = dev->data.gyro_dps.x * DEG_TO_RAD_F;
    dev->data.gyro_rads.y = dev->data.gyro_dps.y * DEG_TO_RAD_F;
    dev->data.gyro_rads.z = dev->data.gyro_dps.z * DEG_TO_RAD_F;

    dev->data.temp_c       = ((float)dev->raw.temp / 333.87f) + 21.0f;
    dev->data.timestamp_ms = timestamp_ms;
    dev->data.valid        = true;
    dev->data_ready        = false;
}

float MPU_GetAccelMagnitude(const IMU_Data_t *data) {
    if (data == NULL) return 0.0f;
    return sqrtf(data->accel_g.x * data->accel_g.x +
                 data->accel_g.y * data->accel_g.y +
                 data->accel_g.z * data->accel_g.z);
}

float MPU_GetTempC(const MPU9250_Handle_t *dev) {
    return (dev != NULL) ? dev->data.temp_c : 0.0f;
}
