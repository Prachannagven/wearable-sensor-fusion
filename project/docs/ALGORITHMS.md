# Signal processing

Most hardware-independent processing modules are pending. The existing magnetometer min/max bias calculation now lives in an independent calibration module. Inputs use `app_types.h` and retain acquisition timestamps. The existing driver-level MPU offsets and BMP280 compensation remain available for bring-up.

| Module | Intended inputs and outputs |
| --- | --- |
| Calibration | Magnetic extrema to per-axis hard-iron midpoint bias is available. The caller collects fresh samples while rotating across all axes. Stationary IMU bias and gravity-reference processing remain pending. |
| Filters | Timestamped scalar and vector samples to moving-average or IIR outputs. Reset or reinitialize after a timing gap. |
| Orientation | Valid accelerometer and gyroscope records to pitch, roll and optionally a quaternion. Magnetic fusion is optional. |
| Step detection | Filtered dynamic acceleration to cumulative steps and recent cadence in steps/min. Account for startup and long pauses. |
| Altitude | Compensated pressure and a valid baseline to relative altitude in meters and trend in meters/s. |
| Feature extraction | IMU, orientation, steps and altitude to `MotionFeatures_t`; emit fast impact evidence before slower aggregation. |
| Heart rate | Timestamped PPG samples to BPM and a quality estimate. Mark low quality or insufficient data invalid. |

Tune and compare against recorded data with known sample times. Keep accelerometer units in g, angular rate in degrees/s and jerk in g/s at the shared boundary.
