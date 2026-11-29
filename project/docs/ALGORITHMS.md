# Signal processing

## Calibration and fusion

Keep the IMU stationary for 500 fresh samples, about five seconds. Reject the window if acceleration norm or vector changes exceed the stationary limits or the gyro rate is high. Estimate gyro bias and initial gravity from the sample means. The MPU driver retains its per-axis accelerometer bias and scale calibration API.

The AK8963 driver applies the factory fuse adjustment. Collect rotating-device extrema with `Calibration_MagAccumulate` and obtain a hard-iron bias with `Calibration_MagGetBias`. Configure it in `APP_MAG_BIAS_X_UT`, `APP_MAG_BIAS_Y_UT` and `APP_MAG_BIAS_Z_UT`. The fusion input remaps native magnetometer axes to MPU axes as (Y, X, −Z). Verify this transform on the breakout.

The unit quaternion `q = (w,x,y,z)` rotates sensor vectors into the +Z-up reference frame. The gyro contributes `0.5 q ⊗ (0,ω)` with ω in rad/s. Madgwick subtracts `β normalize(Jᵀf)`, where `f` is the difference between predicted and measured gravity and, when available, field direction. The magnetic reference is formed by rotating the measured direction into the reference frame and projecting it onto the XZ plane. Euler-integrate over measured dt and normalize. Default β is 0.08 s⁻¹.

Magnetic correction requires fresh data, a plausible magnitude and a sufficient horizontal component. Yaw becomes valid after sustained accepted corrections. It is magnetic heading without declination correction. Failed checks select 6-axis updates and invalidate yaw after a timeout. During freefall or large linear acceleration the gyro propagates attitude. An IMU gap above 50 ms restarts orientation from gravity and skips the gap. Duplicate timestamps are ignored. Subtract predicted gravity in sensor axes, then project the remainder onto gravity to obtain the vertical acceleration.

[Madgwick's technical report](https://x-io.co.uk/downloads/madgwick_internal_report.pdf)

## Motion and altitude

A five-sample average conditions motion features. An EMA conditions vertical acceleration for step peaks. Prominence and a refractory interval reject double counts. Smoothed inter-step rates give cadence and expire after a pause. A trailing window computes dynamic RMS and peak, acceleration variance, gyro RMS, mean pitch and circular mean roll. The fall detector uses raw total acceleration, its derivative and a short dynamic RMS.

The first usable pressure establishes a reference. Smooth pressure with an EMA and compute height in meters as `44330 × (1 − (p/p0)^0.19029496)`. The target evaluates this formula using bounded series over the BMP280 operating range of 30-110 kPa. A two-second history of height and steps supplies altitude trend and height change per step.

## Pulse

Subtract the IR baseline EMA. Smooth the residual with a moving average and low-pass EMA, then detect prominent local peaks. Check contact, AC counts and the AC/DC ratio. Use 300–1500 ms peak intervals for 40–200 BPM, smooth with an EMA and reject isolated jumps. Reset waveform history on a FIFO discontinuity or contact loss. Expire the estimate when beats stop. The quality score reflects signal amplitude. The current output is pulse rate.
