#ifndef APP_CONFIG_H
#define APP_CONFIG_H

#define APP_MODE_BLINKY      1
#define APP_MODE_SENSOR_TEST 2
#define APP_MODE_FULL_SYSTEM 3
#ifndef APP_MODE
#define APP_MODE APP_MODE_SENSOR_TEST
#endif
#if APP_MODE != APP_MODE_BLINKY && APP_MODE != APP_MODE_SENSOR_TEST && APP_MODE != APP_MODE_FULL_SYSTEM
#error Invalid APP_MODE
#endif

#define APP_IMU_POLL_MS       5U /* Poll data-ready faster than the 100 Hz conversion clock. */
#define APP_PPG_PERIOD_MS    10U
#define APP_BARO_PERIOD_MS   40U
#define APP_FEATURE_PERIOD_MS 100U
#define APP_CLASS_PERIOD_MS  200U
#define APP_DISPLAY_PERIOD_MS 400U
#define APP_TELEMETRY_PERIOD_MS 200U
#define APP_ALTITUDE_WINDOW_MS 2000U

/* Set only after a labeled trial confirms polarity on the fixed wearer mount:
 * +1 or -1 for the sign of forward phase acceleration on the MPU X axis. */
#ifndef APP_DIRECTION_POLARITY
#define APP_DIRECTION_POLARITY 0
#endif
#if APP_DIRECTION_POLARITY < -1 || APP_DIRECTION_POLARITY > 1
#error Invalid APP_DIRECTION_POLARITY
#endif

/* Native AK8963 hard-iron bias in microtesla from a rotating-device calibration. */
#ifndef APP_MAG_BIAS_X_UT
#define APP_MAG_BIAS_X_UT 0.0f
#endif
#ifndef APP_MAG_BIAS_Y_UT
#define APP_MAG_BIAS_Y_UT 0.0f
#endif
#ifndef APP_MAG_BIAS_Z_UT
#define APP_MAG_BIAS_Z_UT 0.0f
#endif
#endif
