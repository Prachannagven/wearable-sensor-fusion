#ifndef APP_CONFIG_H
#define APP_CONFIG_H
#define APP_MODE_BLINKY 1
#define APP_MODE_SENSOR_TEST 2
#define APP_MODE_FULL_SYSTEM 3
#ifndef APP_MODE
#define APP_MODE APP_MODE_SENSOR_TEST
#endif
#if APP_MODE < APP_MODE_BLINKY || APP_MODE > APP_MODE_FULL_SYSTEM
#error Select one of the three APP_MODE values.
#endif
#define APP_STARTUP_MS 100u
#define APP_OLED_SH1106 0
#define APP_ACCEL_RANGE 2u /* +/- 8 g */
#define APP_GYRO_RANGE 2u /* +/- 1000 degrees/s */
#define APP_MPU_DLPF 3u /* 1 kHz internal sampling with this DLPF. */
#define APP_PPG_RED_CURRENT 6u
#define APP_PPG_IR_CURRENT 6u
#define APP_LED_MS 500u
#define APP_PROBE_MS 1000u
#define APP_IMU_MS 10u
#define APP_PPG_MS 10u
#define APP_BARO_MS 50u
#define APP_CLASSIFY_MS 200u
#define APP_DISPLAY_MS 250u
#define APP_TELEMETRY_MS 200u
#endif
