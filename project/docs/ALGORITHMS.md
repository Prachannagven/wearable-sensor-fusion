# Signal processing

All default thresholds in `Inc/thresholds.h` are provisional firmware estimates. Use labeled measurements from the intended mounting and activity protocols to calibrate them.

- **Startup calibration.** Collect approximately five seconds of stationary IMU data. Gyro magnitude and gravity magnitude checks restart the window on motion or a long sample gap. Gyro offsets are averaged, and available pressure samples establish the barometric reference. Pitch and roll are initialized from gravity.
- **Orientation.** Integrate gyro rates using elapsed sample time. The complementary filter corrects pitch and roll toward the accelerometer when the magnitude is close to 1 g. A gravity unit vector projects vertically aligned acceleration. Six-axis data leave absolute yaw unobservable.
- **Steps and cadence.** A first-order low-pass filter feeds peak and trough detection with prominence and interval requirements. Count independently of activity. Smooth valid inter-step cadence and expire it when no recent step exists.
- **Features.** Track approximately two seconds of downsampled vertical acceleration, pitch and forward-axis acceleration. Derive rolling variance, RMS, pitch range and forward-axis mean. Evaluate instantaneous acceleration magnitude, jerk, vertical acceleration and angular-rate magnitude at each IMU sample.
- **Altitude.** Apply BMP280 calibration coefficients to raw pressure and temperature. Compute barometric height relative to the startup pressure, smooth it, and compare time- and step-stamped values over about three seconds.
- **Heart rate.** Estimate the IR DC baseline and filter the residual. Accept optical peaks within the configured inter-beat range after signal-quality checks. Smooth consistent intervals and clear validity when the optical signal drifts outside its usable amplitude or becomes stale. LED current, pulse morphology and contact can affect all results.

Calibration starts on reset. For each intended wearable placement, gather matched ground truth for cadence and steps, multiple stairs and nonstairs, optical heart rate, and fall-like and nonfall motions. Direction requires mounting and gait calibration before enabling its thresholds.
