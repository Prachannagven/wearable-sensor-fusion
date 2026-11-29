# Activity and fall transitions

The thresholds in `Inc/thresholds.h` are initial settings requiring labeled trials on the intended mount.

## Activity

- **Still** requires sustained low dynamic RMS, variance and gyro RMS with no recent steps. RMS and cadence limits relax while already still.
- **Walking** requires cadence based on at least two steps and sufficient dynamic RMS. Missing pressure evidence permits level walking.
- **Running** requires cadence of at least 190 steps/min and a dynamic peak of at least 0.45 g. The current running state holds down to 175 steps/min and 0.35 g. Recheck these provisional cadence limits with labeled running captures.
- **Stairs** takes priority over walking and running once confirmed. The rules require gait evidence, at least two steps over four seconds, height change per step between 0.035 and 0.32 m, and vertical speed of at least 0.06 m/s in either direction. The current stair state holds down to 0.04 m/s in the same direction.
- A candidate must repeat across windows and persist for 1000 ms, or 800 ms for contradictory evidence leading to unknown. Expired inertial or step evidence starts a 1000 ms invalid-data timer and immediately clears direction and confidence.
- Direction uses signed forward-axis acceleration near accepted step peaks. `APP_DIRECTION_POLARITY` defaults to zero pending a labeled mounting trial. A valid score uses at least three recent steps, acceleration magnitude, phase-sign consistency, hysteresis and 500 ms dwell.

## Fall

| Current state | Condition | Result |
| --- | --- | --- |
| Monitoring | Acceleration ≥2.2 g **or** absolute jerk ≥12 g/s **or** acceleration ≤0.55 g for 80 ms **or** gyro ≥180 °/s with tilt change ≥45° | Timestamp candidate and enter impact verification. |
| Impact verification | A hard jolt at or after candidate entry qualifies on its own. A hard jolt is ≥2.2 g, or rising jerk ≥30 g/s at ≥1.2 g. Weaker candidates can qualify within 1200 ms through an impact ≥1.8 g, gyro ≥180 °/s, tilt change ≥45°, or fast RMS ≥0.30 g. | Enter inactivity check. |
| Impact verification | 1200 ms expires before corroboration | Reject and return to monitoring. |
| Inactivity check | Fast RMS ≤0.06 g, acceleration magnitude within 0.25 g of 1 g, and angular speed ≤12 °/s start the six-second stillness timer. | Latch and count the alert. Retain the event timestamp. |
| Inactivity check | Fast RMS ≥0.12 g, angular speed ≥24 °/s, or acceleration outside the resting range persists for 1200 ms, or 12000 ms elapse in this state. | Reject and return to monitoring. |
| Alert active | Onboard button or console `D` | Acknowledge and return to monitoring. Retain the confirmed event and counts. |

Fast RMS is measured against a slowly changing acceleration baseline. The hysteresis band retains an active stillness timer and clears the recovery timer. Missing motion samples cancel both timers. Optional pressure and pulse changes annotate the event. Movement classification has no effect on the alert latch. This detector has no clinical validation.
