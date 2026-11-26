# Signal processing

Most hardware-independent processing modules are pending. The existing magnetometer min/max bias calculation now lives in an independent calibration module. Inputs use `app_types.h` and retain acquisition timestamps. The existing driver-level MPU offsets and BMP280 compensation remain available for bring-up.

| Module | Intended inputs and outputs |
| --- | --- |
| Calibration | Magnetic extrema to per-axis hard-iron midpoint bias is available. The caller collects fresh samples while rotating across all axes. The IMU filter collects 500 stationary samples at startup for gyro bias and its resting gravity reference. |
| Filters | Median, moving-average, exponential and Madgwick filters back the IMU and PPG paths. IMU integration uses elapsed sample time. PPG smoothing uses FIFO order and the configured sample rate. |
| Orientation | The 6-axis IMU Madgwick filter publishes a normalized quaternion, pitch, roll and tilt relative to the resting reference. Magnetometer-assisted heading remains pending. |
| Step detection | Filtered dynamic acceleration to cumulative steps and recent cadence in steps/min. Account for startup and long pauses. |
| Altitude | Compensated pressure and a valid baseline to relative altitude in meters and trend in meters/s. |
| Feature extraction | IMU, orientation, steps and altitude to `MotionFeatures_t`; emit fast impact evidence before slower aggregation. |
| Heart rate | The PPG filter publishes a cleaned IR waveform and a quality flag. The BPM filter smooths supplied estimates and reports whether it accepted a fresh estimate. Beat detection remains pending. |

Tune and compare against recorded data with known sample times. Keep accelerometer units in g, angular rate in degrees/s and jerk in g/s at the shared boundary.
