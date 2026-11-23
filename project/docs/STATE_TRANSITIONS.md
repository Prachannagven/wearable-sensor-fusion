# Activity and emergency state transitions

The interfaces and transitions here are intended behavior. Classifiers and thresholds still require implementation and validation with labeled trials.

## Activity and direction

Begin in `ACT_UNKNOWN` until sufficient evidence arrives. Low motion supports `ACT_STANDING_STILL`. Sustained gait supports `ACT_WALKING`, and higher sustained cadence and impact support `ACT_RUNNING`. Sustained positive or negative altitude trend with gait supports `ACT_WALKING_UPSTAIRS` or `ACT_WALKING_DOWNSTAIRS`. Apply dwell and hysteresis when entering and leaving states. Losing usable features may return the activity to unknown.

Estimate direction independently for walking or running. Use `DIR_FORWARD` or `DIR_BACKWARD` only with sufficient directional evidence. Emit `DIR_UNKNOWN` for ambiguous movement and all other states. Report confidence separately.

## Falls

| Current state | Evidence or input | Intended next state |
| --- | --- | --- |
| `FALL_STATE_MONITORING` | Rapid motion path detects an impact candidate | `FALL_STATE_IMPACT_VERIFY` |
| `FALL_STATE_IMPACT_VERIFY` | Corroborating peak, tilt or motion evidence within the verification window | `FALL_STATE_INACTIVITY_CHECK` |
| `FALL_STATE_IMPACT_VERIFY` | Evidence rejected or verification expires | `FALL_STATE_MONITORING` |
| `FALL_STATE_INACTIVITY_CHECK` | Required post-impact stillness is observed | `FALL_STATE_ALERT_ACTIVE` and record confirmation time |
| `FALL_STATE_INACTIVITY_CHECK` | Sustained motion resumes, candidate is invalidated or evaluation expires | `FALL_STATE_MONITORING` |
| `FALL_STATE_ALERT_ACTIVE` | Application acknowledges the latched alert | `FALL_STATE_MONITORING` |

Activity changes do not clear an alert. Use the fast motion path for impacts that could disappear within an activity window. Tune timing, hysteresis, and behavior with invalid or stale evidence before field use.
