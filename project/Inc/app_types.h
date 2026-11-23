#ifndef APP_TYPES_H
#define APP_TYPES_H

#ifdef __cplusplus
extern "C" {
#endif

#include "periph-drivers/rcc.h"

typedef enum {
    SENSOR_OK            = 0,  /**< Operation succeeded */
    SENSOR_ERR_BUS       = -1, /**< Bus transfer error */
    SENSOR_ERR_TIMEOUT   = -2, /**< Peripheral timed out */
    SENSOR_ERR_ID        = -3, /**< Unexpected WHO_AM_I / Chip ID / Part ID */
    SENSOR_ERR_PARAM     = -4, /**< Invalid argument or null pointer */
    SENSOR_ERR_NOT_READY = -5, /**< New sample not ready */
    SENSOR_BUSY          = -6  /**< Bus or DMA transfer active */
} Sensor_Status_t;

typedef struct {
    float x;
    float y;
    float z;
} Vec3f_t;

typedef struct {
    int16_t x;
    int16_t y;
    int16_t z;
} Vec3i16_t;

typedef struct {
    float w;
    float x;
    float y;
    float z;
} Quat4f_t;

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

typedef enum {
    FALL_STATE_MONITORING       = 0,
    FALL_STATE_IMPACT_VERIFY    = 1,
    FALL_STATE_INACTIVITY_CHECK = 2,
    FALL_STATE_ALERT_ACTIVE     = 3
} Fall_State_t;

#ifdef __cplusplus
}
#endif

#endif /* APP_TYPES_H */
