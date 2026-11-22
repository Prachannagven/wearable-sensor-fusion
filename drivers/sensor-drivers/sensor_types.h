#ifndef SENSOR_TYPES_H
#define SENSOR_TYPES_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>
#include "stm32f4xx_hal.h"

/**
 * @brief Common status codes returned by all sensor and peripheral drivers.
 */
typedef enum {
    SENSOR_OK            = 0,  /**< Operation succeeded */
    SENSOR_ERR_BUS       = -1, /**< I2C/SPI/UART HAL transfer error */
    SENSOR_ERR_TIMEOUT   = -2, /**< Peripheral did not respond within timeout */
    SENSOR_ERR_ID        = -3, /**< Unexpected WHO_AM_I / Chip ID / Part ID */
    SENSOR_ERR_PARAM     = -4, /**< Invalid function argument or null pointer */
    SENSOR_ERR_NOT_READY = -5, /**< Sensor has no new data available yet */
    SENSOR_BUSY          = -6  /**< DMA or bus transaction already in progress */
} Sensor_Status_t;

/**
 * @brief 3D floating-point vector (acceleration, angular velocity, gravity, etc.).
 */
typedef struct {
    float x;
    float y;
    float z;
} Vec3f_t;

/**
 * @brief 3D signed 16-bit raw sensor vector directly from ADC registers.
 */
typedef struct {
    int16_t x;
    int16_t y;
    int16_t z;
} Vec3i16_t;

/**
 * @brief Unit orientation quaternion (w + xi + yj + zk) for AHRS / Madgwick output.
 */
typedef struct {
    float w;
    float x;
    float y;
    float z;
} Quat4f_t;

/**
 * @brief 7-state human activity classification labels.
 */
typedef enum {
    ACT_UNKNOWN            = 0,
    ACT_STANDING_STILL     = 1,
    ACT_WALKING_FORWARD    = 2,
    ACT_WALKING_BACKWARD   = 3,
    ACT_WALKING_UPSTAIRS   = 4,
    ACT_WALKING_DOWNSTAIRS = 5,
    ACT_RUNNING            = 6,
    ACT_FALLEN_DOWN        = 7
} Activity_State_t;

/**
 * @brief Fast 100 Hz fall-detection state machine states.
 */
typedef enum {
    FALL_STATE_MONITORING       = 0, /**< Normal monitoring for impact/jerk spike */
    FALL_STATE_IMPACT_VERIFY    = 1, /**< Verifying large tilt change + baro height drop */
    FALL_STATE_INACTIVITY_CHECK = 2, /**< Confirming 2-3 s of post-impact stillness */
    FALL_STATE_ALERT_ACTIVE     = 3  /**< Fall confirmed; buzzer + telemetry alert active */
} Fall_State_t;

#ifdef __cplusplus
}
#endif

#endif /* SENSOR_TYPES_H */
