#ifndef APP_TYPES_H
#define APP_TYPES_H
#include <stdbool.h>
#include <stdint.h>

/* Components along sensor axes, in the units of the owning measurement. */
typedef struct { float x, y, z; } Vec3;
/* Local uptime in milliseconds (modulo 2^32), with sample validity. */
typedef struct { uint32_t ms; bool valid; } SampleTime;
/* IMU in g and degrees/s, barometer in Pa and C, PPG in ADC counts. */
typedef struct { SampleTime time; Vec3 accel, gyro; } ImuSample;
typedef struct { SampleTime time; float pressure_pa, temperature_c; } BaroSample;
typedef struct { SampleTime time; uint16_t red, ir; } PpgSample;
typedef struct {
    SampleTime time;
    /* Signed degrees x 10^7; speed in mm/s, UTC in ms since midnight. */
    int32_t latitude_e7, longitude_e7;
    uint32_t speed_mm_s, utc_ms;
    bool speed_valid;
} GpsFix;
typedef enum {
    MOVEMENT_UNKNOWN, NO_MOVEMENT, WALKING, RUNNING, STAIRS_UP, STAIRS_DOWN
} MovementState;
typedef enum { DIRECTION_UNKNOWN, DIRECTION_FORWARD, DIRECTION_BACKWARD } Direction;
typedef enum { EMERGENCY_NORMAL, EMERGENCY_POSSIBLE_FALL, EMERGENCY_CONFIRMED_FALL } EmergencyState;

enum {
    SENSOR_IMU = 1u << 0, SENSOR_BARO = 1u << 1, SENSOR_PPG = 1u << 2,
    SENSOR_GPS = 1u << 3, SENSOR_OLED = 1u << 4, SENSOR_CALIBRATED = 1u << 5
};
typedef struct {
    /* Local milliseconds, foreground updates, steps and sensor validity bits. */
    uint32_t ms, sequence, steps, sensor_status;
    /* Transport errors, dropped data and skipped periods since boot. */
    uint32_t i2c_errors, spi_errors, uart_dropped, gps_dropped, ppg_dropped, missed_periods;
    /* spm, degrees, g, g/s, degrees/s and meters, respectively. */
    float cadence, pitch, roll, acceleration, dynamic_acceleration, jerk, gyro, altitude;
    /* Pascals, meters/s and beats/minute, respectively. */
    float pressure, altitude_trend, bpm;
    bool motion_valid, altitude_valid, heart_valid, activity_valid;
    /* Last suspected fall in local milliseconds and confirmed-fall acknowledgment. */
    uint32_t fall_ms;
    bool fall_acknowledged;
    GpsFix gps;
    MovementState movement;
    Direction direction;
    EmergencyState emergency;
} SystemState;
#endif
