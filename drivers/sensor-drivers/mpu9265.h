#ifndef MPU9265_H
#define MPU9265_H

#ifdef __cplusplus
extern "C" {
#endif

#include "sensor_types.h"

/* 8-bit shifted I2C addresses for STM32 HAL */
#define MPU9265_I2C_ADDR_LOW    (0x68U << 1)
#define MPU9265_I2C_ADDR_HIGH   (0x69U << 1)
#define AK8963_I2C_ADDR         (0x0CU << 1)

/* 14 bytes: Accel(6) + Temp(2) + Gyro(6) */
#define MPU9265_DMA_BUF_LEN     14U

typedef enum {
    MPU_ACCEL_2G  = 0x00,
    MPU_ACCEL_4G  = 0x01,
    MPU_ACCEL_8G  = 0x02,
    MPU_ACCEL_16G = 0x03
} MPU_AccelRange_t;

typedef enum {
    MPU_GYRO_250DPS  = 0x00,
    MPU_GYRO_500DPS  = 0x01,
    MPU_GYRO_1000DPS = 0x02,
    MPU_GYRO_2000DPS = 0x03
} MPU_GyroRange_t;

typedef enum {
    MPU_DLPF_250HZ = 0x00,
    MPU_DLPF_184HZ = 0x01,
    MPU_DLPF_92HZ  = 0x02,
    MPU_DLPF_41HZ  = 0x03,
    MPU_DLPF_20HZ  = 0x04,
    MPU_DLPF_10HZ  = 0x05,
    MPU_DLPF_5HZ   = 0x06
} MPU_DLPF_t;

typedef enum {
    MPU_PWR_NORMAL = 0,
    MPU_PWR_SLEEP  = 1,
    MPU_PWR_CYCLE  = 2
} MPU_PowerMode_t;

typedef struct {
    MPU_AccelRange_t accel_range;
    MPU_GyroRange_t  gyro_range;
    MPU_DLPF_t       dlpf_cfg;
    uint8_t          sample_rate_div;   /* Fs = 1000 / (1 + div), e.g., 9 -> 100 Hz */
    bool             enable_drdy_int;
} MPU9265_Config_t;

typedef struct {
    Vec3f_t gyro_bias_dps;              /* Static gyro offset (deg/s) */
    Vec3f_t accel_bias_g;               /* Static accel offset (g) */
    Vec3f_t accel_scale;                /* Per-axis scale correction (default 1.0f) */
    Vec3f_t g_ref;                      /* Unit gravity vector recorded when upright */
    bool    is_calibrated;
} MPU9265_Calib_t;

typedef struct {
    Vec3i16_t accel;
    Vec3i16_t gyro;
    int16_t   temp;
    Vec3i16_t mag;                      /* Optional AK8963 */
} MPU9265_RawData_t;

typedef struct {
    Vec3f_t  accel_g;                   /* Calibrated acceleration in g */
    Vec3f_t  gyro_dps;                  /* Calibrated angular velocity in deg/s */
    Vec3f_t  gyro_rads;                 /* Calibrated angular velocity in rad/s */
    Vec3f_t  mag_uT;                    /* Optional magnetometer in microTesla */
    float    temp_c;
    uint32_t timestamp_ms;
} MPU9265_Data_t;

typedef struct {
    I2C_HandleTypeDef *hi2c;
    uint16_t           dev_addr;
    MPU9265_Config_t   config;
    MPU9265_Calib_t    calib;
    MPU9265_RawData_t  raw;
    MPU9265_Data_t     data;
    uint8_t            dma_buf[MPU9265_DMA_BUF_LEN];
    float              accel_lsb_per_g;
    float              gyro_lsb_per_dps;
    volatile bool      dma_busy;
    volatile bool      data_ready;
    volatile bool      int_flag;
} MPU9265_Handle_t;

/* ==================== Init & Configuration ==================== */

/**
 * @brief Initialize the MPU-92/65: wake chip, verify WHO_AM_I, apply ranges/DLPF/sample rate,
 *        and set LSB scale factors.
 */
Sensor_Status_t MPU_Init(MPU9265_Handle_t *dev, I2C_HandleTypeDef *hi2c, uint16_t dev_addr, const MPU9265_Config_t *cfg);

/**
 * @brief Trigger a full hardware reset via PWR_MGMT_1 and wait for the chip to reboot (~100 ms).
 */
Sensor_Status_t MPU_Reset(MPU9265_Handle_t *dev);

/**
 * @brief Read the WHO_AM_I register (0x75) to verify I2C communication and chip identity
 *        (typically 0x70 for MPU-6500, 0x71 for MPU-9250, or 0x73 for MPU-9255).
 */
Sensor_Status_t MPU_WhoAmI(MPU9265_Handle_t *dev, uint8_t *who_am_i);

/**
 * @brief Configure accelerometer full-scale range (+-2g/4g/8g/16g) and update accel_lsb_per_g.
 */
Sensor_Status_t MPU_SetAccelRange(MPU9265_Handle_t *dev, MPU_AccelRange_t range);

/**
 * @brief Configure gyroscope full-scale range (+-250/500/1000/2000 dps) and update gyro_lsb_per_dps.
 */
Sensor_Status_t MPU_SetGyroRange(MPU9265_Handle_t *dev, MPU_GyroRange_t range);

/**
 * @brief Set the onboard Digital Low-Pass Filter (DLPF) cutoff bandwidth for accel and gyro.
 */
Sensor_Status_t MPU_SetDLPF(MPU9265_Handle_t *dev, MPU_DLPF_t dlpf);

/**
 * @brief Set the sample rate divider register (SMPLRT_DIV): Fs = 1000 Hz / (1 + div).
 */
Sensor_Status_t MPU_SetSampleRate(MPU9265_Handle_t *dev, uint8_t div);

/**
 * @brief Enable or disable the hardware Data-Ready (DRDY) interrupt on the sensor INT pin.
 */
Sensor_Status_t MPU_EnableDataReadyINT(MPU9265_Handle_t *dev, bool enable);

/**
 * @brief Switch the IMU between normal operation, low-power sleep, or accel-only cycle mode.
 */
Sensor_Status_t MPU_SetPowerMode(MPU9265_Handle_t *dev, MPU_PowerMode_t mode);

/* ==================== Calibration ==================== */

/**
 * @brief Sample the stationary gyroscope num_samples times (e.g., 500 samples over 5 s),
 *        average each axis, and store the result in dev->calib.gyro_bias_dps.
 */
Sensor_Status_t MPU_CalibrateGyroStatic(MPU9265_Handle_t *dev, uint16_t num_samples);

/**
 * @brief Average num_samples of stationary accelerometer readings while the wearer stands
 *        upright, normalize the vector, and store it in dev->calib.g_ref for tilt angle reference.
 */
Sensor_Status_t MPU_RecordUprightReference(MPU9265_Handle_t *dev, uint16_t num_samples);

/**
 * @brief Manually inject pre-measured gyro and accel bias offsets instead of running boot calibration.
 */
void            MPU_SetManualOffsets(MPU9265_Handle_t *dev, Vec3f_t gyro_bias_dps, Vec3f_t accel_bias_g);

/**
 * @brief Run the chip's built-in MEMS factory self-test and return % deviation from factory trim.
 */
Sensor_Status_t MPU_SelfTest(MPU9265_Handle_t *dev, float *accel_dev_pct, float *gyro_dev_pct);

/* ==================== Acquisition (Blocking & DMA) ==================== */

/**
 * @brief Perform a blocking 14-byte I2C burst read (accel + temp + gyro) into dev->raw.
 *        Best used during startup calibration and initial bring-up.
 */
Sensor_Status_t MPU_ReadRaw_Blocking(MPU9265_Handle_t *dev);

/**
 * @brief Kick off a non-blocking 14-byte I2C DMA burst read into dev->dma_buf.
 *        Returns SENSOR_BUSY if a transfer is already active.
 */
Sensor_Status_t MPU_ReadAll_DMA_Start(MPU9265_Handle_t *dev);

/**
 * @brief Call from HAL_I2C_MemRxCpltCallback() when the 14-byte DMA transfer finishes.
 *        Unpacks big-endian bytes into dev->raw, clears dma_busy, and sets data_ready = true.
 */
void            MPU_DMA_RxCpltCallback(MPU9265_Handle_t *dev);

/**
 * @brief Call from HAL_GPIO_EXTI_Callback() when the MPU INT pin fires to flag new data ready.
 */
void            MPU_EXTI_Callback(MPU9265_Handle_t *dev);

/* ==================== Conversion & Helpers ==================== */

/**
 * @brief Convert dev->raw counts into physical SI/engineering units (g, deg/s, rad/s, deg C),
 *        subtracting calibration biases and stamping timestamp_ms into dev->data.
 */
void            MPU_ParseRawToSI(MPU9265_Handle_t *dev, uint32_t timestamp_ms);

/**
 * @brief Compute total acceleration magnitude sqrt(ax^2 + ay^2 + az^2) in g for jerk/impact checks.
 */
float           MPU_GetAccelMagnitude(const MPU9265_Data_t *data);

/**
 * @brief Return the latest internal die temperature in degrees Celsius.
 */
float           MPU_GetTempC(const MPU9265_Handle_t *dev);

/* ==================== Optional Magnetometer (AK8963) ==================== */

/**
 * @brief Enable I2C bypass mode so the STM32 can talk directly to the internal AK8963 magnetometer.
 */
Sensor_Status_t MPU_Mag_EnableBypass(MPU9265_Handle_t *dev, bool enable);

/**
 * @brief Verify AK8963 device ID, read factory sensitivity adjustment (ASA) values, and start continuous mode.
 */
Sensor_Status_t MPU_Mag_Init(MPU9265_Handle_t *dev);

/**
 * @brief Read raw 3-axis magnetometer counts from the AK8963 into dev->raw.mag.
 */
Sensor_Status_t MPU_Mag_ReadRaw(MPU9265_Handle_t *dev);

/**
 * @brief Collect magnetometer samples during figure-8 motion to estimate hard-iron bias offsets.
 */
Sensor_Status_t MPU_Mag_Calibrate(MPU9265_Handle_t *dev, uint16_t num_samples);

#ifdef __cplusplus
}
#endif

#endif /* MPU9265_H */
