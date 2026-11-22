# State transitions

## Movement

The current state and a time-stamped candidate are tracked separately. A candidate must persist for 600 ms (1 second for stationary) and the current state must have met its dwell time. Missing/stale motion data invalidate the classification immediately.

| Candidate | Evidence |
| --- | --- |
| Still | Cadence below walking threshold, with low acceleration variance and gyro magnitude |
| Walking | Valid cadence with insufficient running or stair evidence |
| Running | Cadence and vertical acceleration RMS exceed entry thresholds; lower exit thresholds provide hysteresis |
| Stairs up/down | Stepping plus the corresponding pressure-derived trend, minimum step count and height per step, and a supporting pitch range |
| Unknown | Stale IMU, insufficient recent data or motion without sufficient stepping evidence |

Stairs can be entered directly from still when evidence persists. Losing stair evidence while stepping returns the classification to walking or running. Direction is independent of GPS and defaults to unknown until mounting and gait thresholds have been calibrated.

## Emergency

Normal transitions to Possible Fall on magnitude, jerk or rotation evidence. The recent orientation buffer is retained to compare pre-event and post-event posture. Possible Fall confirms when an impact has been observed, posture differs sufficiently from the pre-event baseline, and quiet persists for 1.2 seconds. It rejects after 3.5 seconds without confirmation, or after 500 ms of active movement without posture or fresh impact evidence. Invalid data break the quiet interval.

Confirmed Fall is latched. Send uppercase `A` over USART1 in full mode to acknowledge and reset it. Watch `state.fall` for timestamps and suspected, confirmed and rejected counts. Test these provisional conditions against labeled motion before using the state output for any real-world decision.
