#include "sensor-drivers/ak8963.h"
#include "mpu9250_registers.h"

#define MPU_I2C_MST_CTRL    0x24U
#define MPU_I2C_SLV0_ADDR   0x25U
#define MPU_I2C_SLV0_REG    0x26U
#define MPU_I2C_SLV0_CTRL   0x27U
#define MPU_EXT_SENS_DATA   0x49U
#define MPU_I2C_SLV0_NACK   0x01U
#define MPU_I2C_SLV4_ADDR   0x31U
#define MPU_I2C_SLV4_REG    0x32U
#define MPU_I2C_SLV4_DO     0x33U
#define MPU_I2C_SLV4_CTRL   0x34U
#define MPU_I2C_SLV4_DI     0x35U
#define MPU_I2C_MST_STATUS  0x36U
#define MPU_SLV4_ENABLE     0x80U
#define MPU_SLV4_DONE       0x40U
#define MPU_LOST_ARB        0x20U
#define MPU_SLV4_NACK       0x10U
#define MPU_I2C_CLOCK_400KHZ 0x4DU /* WAIT_FOR_ES + 400 kHz. */

#define AK8963_ADDR        0x0CU
#define AK8963_WIA         0x00U
#define AK8963_ST1         0x02U


#define AK8963_CNTL1       0x0AU
#define AK8963_ASAX        0x10U
#define AK8963_ID          0x48U

static Sensor_Status_t aux_transfer(MPU9250_Handle_t *imu, uint8_t reg, uint8_t *value, bool read) {
    Sensor_Status_t st = MPU9250_WriteRegister(imu, MPU_I2C_SLV4_ADDR,
                                               AK8963_ADDR | (read ? 0x80U : 0U));
    if (st != SENSOR_OK) return st;
    st = MPU9250_WriteRegister(imu, MPU_I2C_SLV4_REG, reg);
    if (st != SENSOR_OK) return st;
    if (!read) {
        st = MPU9250_WriteRegister(imu, MPU_I2C_SLV4_DO, *value);
        if (st != SENSOR_OK) return st;
    }
    uint8_t status;
    st = MPU9250_ReadRegisters(imu, MPU_I2C_MST_STATUS, &status, 1U);
    if (st != SENSOR_OK) return st;
    st = MPU9250_WriteRegister(imu, MPU_I2C_SLV4_CTRL, MPU_SLV4_ENABLE);
    if (st != SENSOR_OK) return st;

    uint32_t start = GetTick_ms();
    do {
        st = MPU9250_ReadRegisters(imu, MPU_I2C_MST_STATUS, &status, 1U);
        if (st != SENSOR_OK) break;
        if ((status & (MPU_LOST_ARB | MPU_SLV4_NACK)) != 0U) {
            st = SENSOR_ERR_BUS;
            break;
        }
        if ((status & MPU_SLV4_DONE) != 0U) {
            if (!read) return SENSOR_OK;
            return MPU9250_ReadRegisters(imu, MPU_I2C_SLV4_DI, value, 1U);
        }
    } while ((GetTick_ms() - start) < 100U);

    (void)MPU9250_WriteRegister(imu, MPU_I2C_SLV4_CTRL, 0U);
    return st == SENSOR_OK ? SENSOR_ERR_TIMEOUT : st;
}

static Sensor_Status_t set_mode(MPU9250_Handle_t *imu, uint8_t mode) {
    Sensor_Status_t st = aux_transfer(imu, AK8963_CNTL1, &mode, false);
    if (st == SENSOR_OK) Delay_ms(1U);
    return st;
}

Sensor_Status_t AK8963_Init(AK8963_Handle_t *dev, MPU9250_Handle_t *imu) {
    if (dev == NULL || imu == NULL) return SENSOR_ERR_PARAM;
    dev->imu = imu;
    dev->initialized = false;
    dev->who_am_i = 0U;
    imu->data.mag_valid = false;

    Sensor_Status_t st = MPU9250_WriteRegister(imu, MPU_I2C_MST_CTRL, MPU_I2C_CLOCK_400KHZ);
    if (st != SENSOR_OK) return st;
    st = MPU9250_WriteRegister(imu, MPU9250_REG_USER_CTRL, MPU9250_I2C_MST_EN | MPU9250_I2C_IF_DIS);
    if (st != SENSOR_OK) return st;

    uint8_t id;
    st = aux_transfer(imu, AK8963_WIA, &id, true);
    if (st != SENSOR_OK) return st;
    dev->who_am_i = id;
    if (id != AK8963_ID) return SENSOR_ERR_ID;
    st = set_mode(imu, 0x00U); /* Power down before changing mode. */
    if (st != SENSOR_OK) return st;
    st = set_mode(imu, 0x0FU); /* Factory sensitivity fuse access. */
    if (st != SENSOR_OK) return st;

    uint8_t asa[3];
    for (uint8_t i = 0U; i < sizeof(asa); i++) {
        st = aux_transfer(imu, (uint8_t)(AK8963_ASAX + i), &asa[i], true);
        if (st != SENSOR_OK) break;
    }
    Sensor_Status_t power_down = set_mode(imu, 0x00U);
    if (st != SENSOR_OK) return st;
    if (power_down != SENSOR_OK) return power_down;
    if (asa[0] == 0U || asa[0] == 255U || asa[1] == 0U || asa[1] == 255U ||
        asa[2] == 0U || asa[2] == 255U) return SENSOR_ERR_ID;

    dev->adjustment.x = ((float)asa[0] - 128.0f) / 256.0f + 1.0f;
    dev->adjustment.y = ((float)asa[1] - 128.0f) / 256.0f + 1.0f;
    dev->adjustment.z = ((float)asa[2] - 128.0f) / 256.0f + 1.0f;
    st = set_mode(imu, 0x16U); /* Continuous 100 Hz, 16-bit. */
    if (st != SENSOR_OK) return st;
    st = MPU9250_WriteRegister(imu, MPU_I2C_SLV0_ADDR, AK8963_ADDR | 0x80U);
    if (st != SENSOR_OK) return st;
    st = MPU9250_WriteRegister(imu, MPU_I2C_SLV0_REG, AK8963_ST1);
    if (st != SENSOR_OK) return st;
    /* Shadow ST1, six data bytes and ST2 on each MPU sampling cycle. */
    st = MPU9250_WriteRegister(imu, MPU_I2C_SLV0_CTRL, 0x88U);
    dev->initialized = st == SENSOR_OK;
    return st;
}

Sensor_Status_t AK8963_ReadSample(AK8963_Handle_t *dev) {
    if (dev == NULL || !dev->initialized) return SENSOR_ERR_PARAM;
    MPU9250_Handle_t *imu = dev->imu;
    uint8_t status;
    Sensor_Status_t st = MPU9250_ReadRegisters(imu, MPU_I2C_MST_STATUS, &status, 1U);
    imu->data.mag_valid = false;
    if (st != SENSOR_OK) return st;
    if ((status & (MPU_I2C_SLV0_NACK | MPU_LOST_ARB)) != 0U) return SENSOR_ERR_BUS;
    uint8_t data[8];
    st = MPU9250_ReadRegisters(imu, MPU_EXT_SENS_DATA, data, sizeof(data));
    if (st != SENSOR_OK) return st;
    if ((data[0] & 0x03U) != 0x01U || (data[7] & 0x18U) != 0x10U) return SENSOR_ERR_NOT_READY;

    const float scale = 4912.0f / 32760.0f;
    imu->data.mag_uT.x = (float)(int16_t)((uint16_t)data[2] << 8 | data[1]) * scale * dev->adjustment.x;
    imu->data.mag_uT.y = (float)(int16_t)((uint16_t)data[4] << 8 | data[3]) * scale * dev->adjustment.y;
    imu->data.mag_uT.z = (float)(int16_t)((uint16_t)data[6] << 8 | data[5]) * scale * dev->adjustment.z;
    imu->data.mag_timestamp_ms = imu->data.timestamp_ms;
    imu->data.mag_valid = true;
    return SENSOR_OK;
}
