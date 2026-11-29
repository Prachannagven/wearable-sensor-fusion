#ifndef APP_TYPES_H
#define APP_TYPES_H

#include <stdint.h>
#include <stdbool.h>

/* Sensor calls return these stable status codes. Data is usable only on success. */
typedef enum {
    SENSOR_OK = 0,             /**< Operation succeeded. */
    SENSOR_ERR_BUS = -1,       /**< Bus transfer failed. */
    SENSOR_ERR_TIMEOUT = -2,   /**< A bounded wait expired. */
    SENSOR_ERR_ID = -3,        /**< Unexpected device identification. */
    SENSOR_ERR_PARAM = -4,     /**< Invalid argument or null pointer. */
    SENSOR_ERR_NOT_READY = -5, /**< Fresh usable data is unavailable. */
    SENSOR_BUSY = -6           /**< Another transaction is in progress. */
} Sensor_Status_t;

/* Values and slot order are part of the full-system CSV protocol. */
typedef enum {
    SENSOR_HEALTH_UNKNOWN = 0,
    SENSOR_HEALTH_WAITING,
    SENSOR_HEALTH_READY,
    SENSOR_HEALTH_FAULT
} SensorHealth_t;

typedef enum {
    SENSOR_SLOT_IMU, SENSOR_SLOT_MAG, SENSOR_SLOT_BARO,
    SENSOR_SLOT_PPG, SENSOR_SLOT_GPS, SENSOR_SLOT_OLED, SENSOR_SLOT_COUNT
} SensorSlot_t;

/* Vector axes use their containing sample's frame, units, time and validity. */
typedef struct {
    float x; /**< X component. */
    float y; /**< Y component. */
    float z; /**< Z component. */
} Vec3f_t;

typedef struct {
    int16_t x; /**< Raw X component, in counts. */
    int16_t y; /**< Raw Y component, in counts. */
    int16_t z; /**< Raw Z component, in counts. */
} Vec3i16_t;

/* Dimensionless quaternion at the containing orientation's time and validity. */
typedef struct {
    float w; /**< Scalar component. */
    float x; /**< X component of the vector part. */
    float y; /**< Y component of the vector part. */
    float z; /**< Z component of the vector part. */
} Quat4f_t;

typedef enum {
    ACT_UNKNOWN = 0,
    ACT_STANDING_STILL,
    ACT_WALKING,
    ACT_RUNNING,
    ACT_WALKING_UPSTAIRS,
    ACT_WALKING_DOWNSTAIRS
} Activity_State_t;

typedef enum {
    DIR_UNKNOWN = 0,
    DIR_FORWARD,
    DIR_BACKWARD
} Movement_Direction_t;

typedef enum {
    FALL_STATE_MONITORING = 0,
    FALL_STATE_IMPACT_VERIFY = 1,
    FALL_STATE_INACTIVITY_CHECK = 2,
    FALL_STATE_ALERT_ACTIVE = 3
} Fall_State_t;

/* Timestamps are wrapping monotonic milliseconds since boot unless stated otherwise.
 * Fields share their record timestamp and validity unless individually qualified. */
typedef struct {
    uint32_t timestamp_ms;       /**< Acquisition time of acceleration, gyro and temperature. */
    Vec3f_t accel_g;              /**< Acceleration including gravity, in g, sensor axes. */
    Vec3f_t gyro_dps;             /**< Angular velocity, in degrees/s, sensor axes. */
    Vec3f_t gyro_rads;            /**< Same angular velocity in radians/s for existing callers. */
    Vec3f_t mag_uT;               /**< Magnetic field in microtesla, native AK8963 axes, if mag_valid. */
    uint32_t mag_timestamp_ms;    /**< Separate magnetic-field acquisition time, if mag_valid. */
    float temp_c;                 /**< IMU die temperature in degrees Celsius. */
    bool valid;                   /**< Acceleration, gyro and temperature are usable. */
    bool mag_valid;               /**< Magnetic field and its timestamp are usable. */
} IMU_Data_t;

typedef struct {
    float temp_c;                /**< Compensated temperature in degrees Celsius. */
    float pressure_pa;           /**< Compensated pressure in pascals. */
    float rel_altitude_m;        /**< Legacy relative altitude in meters, if altitude_valid. */
    uint32_t timestamp_ms;       /**< Acquisition time of pressure and temperature. */
    bool valid;                  /**< Pressure and temperature are usable. */
    bool altitude_valid;         /**< Relative altitude is usable for this sample. */
} BMP280_Data_t;

typedef struct {
    uint32_t red;                /**< Red photodiode value in ADC counts. */
    uint32_t ir;                 /**< Infrared ADC counts. In legacy single-channel mode this mirrors red. */
    uint32_t timestamp_ms;       /**< Host FIFO service time, or estimated sample time if known. */
    bool valid;                  /**< Both channels contain a usable sample. */
} PPG_Data_t;

typedef struct {
    double latitude;             /**< Signed WGS84 latitude in degrees, if fix_valid. */
    double longitude;            /**< Signed WGS84 longitude in degrees, if fix_valid. */
    uint32_t timestamp_ms;       /**< Host receipt time of the position fix. */
    float speed_kmh;             /**< Ground speed in km/h, if speed_valid. */
    uint32_t speed_timestamp_ms; /**< Host receipt time of the speed report, if speed_valid. */
    bool fix_valid;              /**< Position and its timestamp are usable. */
    bool speed_valid;            /**< Speed and its timestamp are usable. */
    uint8_t satellites_in_view;  /**< Latest receiver-reported GSV count, zero when stale. */
    uint32_t satellites_timestamp_ms;
} GPS_Data_t;

typedef struct {
    uint32_t timestamp_ms;       /**< Time of the latest IMU input used in the estimate. */
    float pitch_deg;             /**< Pitch in degrees. */
    float roll_deg;              /**< Roll in degrees. */
    Quat4f_t attitude;          /**< Unit quaternion from sensor to reference frame, if quaternion_valid. */
    bool valid;                  /**< Pitch and roll are usable. */
    float yaw_deg;               /**< Magnetic-frame yaw in degrees when yaw_valid. */
    bool yaw_valid;              /**< Recent accepted magnetic correction supports yaw. */
    bool quaternion_valid;       /**< Quaternion is usable for this estimate. */
} Orientation_t;

typedef struct {
    uint32_t timestamp_ms;       /**< End of the feature window or time of a fast motion update. */
    float accel_magnitude_g;    /**< Acceleration magnitude including gravity, in g. */
    float dynamic_accel_g;       /**< Magnitude after gravity removal, in g. */
    float jerk_g_s;              /**< Magnitude of dynamic acceleration derivative, in g/s. */
    float angular_rate_dps;      /**< Angular velocity magnitude in degrees/s. */
    float vertical_accel_g;    /**< Gravity-removed vertical sample, g. */
    float accel_rms_g;         /**< Window RMS of dynamic acceleration, g. */
    float gyro_rms_dps;        /**< Window angular-rate RMS, degrees/s. */
    float pitch_mean_deg;      /**< Window average pitch, degrees. */
    float roll_mean_deg;       /**< Window circular mean roll, degrees. */
    float impact_peak_g;       /**< Highest dynamic magnitude in window, g. */
    float accel_variance_g2;     /**< Acceleration magnitude variance across the window, in g squared. */
    uint32_t step_count;         /**< Cumulative steps since application reset. */
    float cadence_spm;           /**< Recent cadence in steps/minute. */
    float pitch_deg;             /**< Most recent usable pitch within the window, in degrees. */
    float roll_deg;              /**< Most recent usable roll within the window, in degrees. */
    float relative_altitude_m;   /**< Filtered altitude above the pressure baseline, in meters. */
    float altitude_trend_m_s;    /**< Filtered altitude change in meters/s, positive upward. */
    uint32_t altitude_timestamp_ms; /**< Acquisition time of the last contributing pressure sample. */
    bool motion_valid;           /**< Inertial magnitudes, jerk and variance are usable. */
    bool steps_valid;            /**< Step count and cadence are usable. */
    bool orientation_valid;      /**< Pitch and roll are usable. */
    bool altitude_valid;         /**< Relative altitude and trend are usable. */
} MotionFeatures_t;

typedef struct {
    uint32_t timestamp_ms;       /**< End time of the contributing PPG window. */
    uint16_t bpm;                /**< Estimated beats per minute, if valid. */
    uint8_t signal_quality_pct;  /**< Dimensionless 0-100 signal quality for that window. */
    bool valid;                  /**< BPM is usable. */
} HeartRate_t;

typedef struct {
    uint32_t timestamp_ms;       /**< Time at which the classification snapshot was assembled. */
    Activity_State_t activity;   /**< Latest movement class, or ACT_UNKNOWN. */
    Movement_Direction_t direction; /**< Latest direction for walking or running, or DIR_UNKNOWN. */
    Fall_State_t fall_state;     /**< Current independent emergency FSM state. */
    uint8_t confidence_pct;      /**< Dimensionless activity confidence, 0-100; 0 when unknown. */
    uint32_t fall_event_ms;      /**< Time of most recent confirmed event, if fall_event_valid. */
    bool fall_event_valid;       /**< A confirmed fall event timestamp is available. */
} Classification_t;

typedef struct {
    uint32_t timestamp_ms;       /**< Time at which the application published this snapshot. */
    Orientation_t orientation; /**< Latest fused attitude. */
    Vec3f_t accel_g;             /**< Most recent raw sensor-frame acceleration, g. */
    Vec3f_t gyro_dps;            /**< Most recent bias-corrected sensor-frame angular rate, degrees/s. */
    uint32_t possible_falls, confirmed_falls, rejected_falls; /**< Event counts since boot. */
    uint32_t missed_releases, motion_overruns, ppg_overflows; /**< Samples or job releases lost since boot. */
    uint32_t uart_rx_errors, telemetry_drops; /**< UART receive faults and unsent rows since boot. */
    MotionFeatures_t motion;    /**< Latest features, with their own timestamps and validity. */
    HeartRate_t heart_rate;     /**< Latest heart rate and its window timestamp. */
    uint16_t last_bpm;          /**< Last valid BPM since boot, or zero before the first estimate. */
    GPS_Data_t gps;             /**< Latest position and speed with their respective times. */
    Classification_t classification; /**< Current activity, direction and emergency states. */
    Sensor_Status_t imu_status; /**< Latest IMU acquisition status at snapshot publication. */
    Sensor_Status_t barometer_status; /**< Latest barometer acquisition status at publication. */
    Sensor_Status_t ppg_status; /**< Latest PPG acquisition status at publication. */
    Sensor_Status_t gps_status; /**< Latest GPS acquisition status at publication. */
    SensorHealth_t sensor_health[SENSOR_SLOT_COUNT];
} SystemState_t;

#endif /* APP_TYPES_H */
