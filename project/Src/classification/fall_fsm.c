
#include "classification/fall_fsm.h"
#include <math.h>
#include <stddef.h>


#include "thresholds.h"
/* ============================================================
   2. HELPER FUNCTIONS
   ============================================================ */


/* Absolute value */

static float abs_float(float x)
{
    return (x < 0.0f) ? -x : x;
}


/* Change FSM state and record transition time */

static void enter_state(
    FallFSM_t *fsm,
    Fall_State_t new_state,
    uint32_t now_ms)
{
    if (new_state == FALL_STATE_IMPACT_VERIFY) ++fsm->possible_count;
    if (new_state == FALL_STATE_ALERT_ACTIVE) ++fsm->confirmed_count;
    if (new_state == FALL_STATE_MONITORING && fsm->current_state != FALL_STATE_ALERT_ACTIVE)
        ++fsm->rejected_count;
    fsm->current_state = new_state;
    fsm->state_enter_ms = now_ms;
}


/* Check whether a pulse measurement is plausible */

static bool pulse_reading_valid(float bpm)
{
    return (bpm >= PULSE_MIN_BPM &&
            bpm <= PULSE_MAX_BPM);
}


/* ============================================================
   3. INITIALIZATION
   ============================================================ */


void FallFSM_Init(FallFSM_t *fsm)
{
    if (fsm == NULL)
        return;

    fsm->current_state = FALL_STATE_MONITORING;

    fsm->possible_count = fsm->confirmed_count = fsm->rejected_count = 0U;
    fsm->state_enter_ms = 0;

    fsm->event_timestamp_ms = 0;
    fsm->confirmation_timestamp_ms = 0;
    fsm->last_confirmed_event_ms = 0;
    fsm->last_confirmed_event_valid = false;


    /* Freefall timer */

    fsm->freefall_since_ms = 0;
    fsm->freefall_timer_active = false;


    /* Stillness timer */

    fsm->still_since_ms = 0;
    fsm->still_timer_active = false;
    fsm->stillness_observed = false;


    /* Movement recovery timer */

    fsm->motion_since_ms = 0;
    fsm->motion_timer_active = false;


    /* Impact verification */

    fsm->candidate_was_hard_jolt = false;


    /* BMP280 reference */

    fsm->event_altitude_m = 0.0f;
    fsm->event_altitude_valid = false;


    /* MAX30102 reference */

    fsm->pulse_baseline_bpm = 0.0f;
    fsm->pulse_baseline_valid = false;


    /* Supporting evidence */

    fsm->pulse_change_observed = false;
    fsm->altitude_change_observed = false;
}


/* ============================================================
   4. RESET EVENT AND RETURN TO MONITORING

   The pulse baseline is intentionally retained.
   ============================================================ */


static void reset_to_monitoring(
    FallFSM_t *fsm,
    uint32_t now_ms)
{
    enter_state(
        fsm,
        FALL_STATE_MONITORING,
        now_ms
    );


    fsm->event_timestamp_ms = 0;
    fsm->confirmation_timestamp_ms = 0;


    fsm->freefall_since_ms = 0;
    fsm->freefall_timer_active = false;


    fsm->still_since_ms = 0;
    fsm->still_timer_active = false;
    fsm->stillness_observed = false;


    fsm->motion_since_ms = 0;
    fsm->motion_timer_active = false;


    fsm->candidate_was_hard_jolt = false;


    fsm->event_altitude_m = 0.0f;
    fsm->event_altitude_valid = false;


    fsm->pulse_change_observed = false;
    fsm->altitude_change_observed = false;
}


/* ============================================================
   5. PULSE BASELINE UPDATE

   Maintain a reference heart rate during normal monitoring.
   The MAX30102 is supporting evidence, not a mandatory
   fall detection condition.
   ============================================================ */


static void update_pulse_baseline(
    FallFSM_t *fsm,
    const FallFSM_Input_t *f)
{
    if (!f->pulse_valid)
        return;

    if (!pulse_reading_valid(f->pulse_bpm))
        return;


    /* First valid measurement */

    if (!fsm->pulse_baseline_valid)
    {
        fsm->pulse_baseline_bpm = f->pulse_bpm;
        fsm->pulse_baseline_valid = true;

        return;
    }


    /* Exponential moving average */

    fsm->pulse_baseline_bpm =
        (1.0f - PULSE_BASELINE_ALPHA) *
        fsm->pulse_baseline_bpm
        +
        PULSE_BASELINE_ALPHA * f->pulse_bpm;
}


/* ============================================================
   6. IMPACT CANDIDATE DETECTION

   Possible triggers:
   1. High acceleration magnitude
   2. High jerk
   3. Sustained freefall-like acceleration

   This only starts verification. It does NOT confirm a fall.
   ============================================================ */


static bool hard_jolt(const FallFSM_Input_t *f)
{
    return f->accel_valid && isfinite(f->accel_mag_g) &&
           (f->accel_mag_g >= IMPACT_CANDIDATE_G ||
            (f->accel_mag_g >= HARD_JOLT_MIN_ACCEL_G && f->jerk_valid &&
             isfinite(f->jerk_g_per_s) && f->jerk_g_per_s >= HARD_JOLT_JERK_G_PER_S));
}

static bool detect_impact_candidate(
    FallFSM_t *fsm,
    const FallFSM_Input_t *f,
    uint32_t now_ms)
{
    const bool has_hard_jolt = hard_jolt(f);
    bool high_jerk = false;
    bool freefall = false;


    /* 2. Sudden acceleration change */

    if (f->jerk_valid && isfinite(f->jerk_g_per_s))
    {
        if (abs_float(f->jerk_g_per_s) >=
            JERK_CANDIDATE_G_PER_S)
        {
            high_jerk = true;
        }
    }


    /* 3. Sustained freefall-like condition */

    if (f->accel_valid && f->accel_mag_g >= 0.0f &&
        f->accel_mag_g <= FREEFALL_ACCEL_MAX_G)
    {
        if (!fsm->freefall_timer_active)
        {
            fsm->freefall_since_ms = now_ms;
            fsm->freefall_timer_active = true;
        }

        else if ((uint32_t)(now_ms -
                 fsm->freefall_since_ms) >=
                 FREEFALL_MIN_DWELL_MS)
        {
            freefall = true;
        }
    }
    else
    {
        fsm->freefall_timer_active = false;
    }


    /* Any candidate initiates verification */

    const bool rapid_tilt = f->gyro_valid && isfinite(f->gyro_mag_dps) &&
                           f->gyro_mag_dps >= GYRO_CORROBORATION_DPS &&
                           f->tilt_valid && isfinite(f->tilt_change_deg) &&
                           abs_float(f->tilt_change_deg) >= TILT_CHANGE_THRESHOLD_DEG;
    if (has_hard_jolt || high_jerk || freefall || rapid_tilt)
    {
        fsm->candidate_was_hard_jolt = has_hard_jolt;

        return true;
    }

    return false;
}


/* ============================================================
   7. START FALL VERIFICATION

   Save event time and reference altitude.
   ============================================================ */


static void start_fall_verification(
    FallFSM_t *fsm,
    const FallFSM_Input_t *f,
    uint32_t now_ms)
{
    enter_state(
        fsm,
        FALL_STATE_IMPACT_VERIFY,
        now_ms
    );

    fsm->event_timestamp_ms = now_ms;


    /* Capture altitude at event */

    if (f->altitude_valid && isfinite(f->altitude_m))
    {
        fsm->event_altitude_m = f->altitude_m;
        fsm->event_altitude_valid = true;
    }
    else
    {
        fsm->event_altitude_valid = false;
    }


    /* Reset previous supporting indications */

    fsm->pulse_change_observed = false;
    fsm->altitude_change_observed = false;


    /* Reset post-event timers */

    fsm->still_timer_active = false;
    fsm->motion_timer_active = false;
    fsm->stillness_observed = false;
}


/* ============================================================
   8. VERIFY SUSPECTED FALL

   Look for corroborating evidence:
   - Impact peak
   - Gyroscope rotation
   - Significant tilt change
   - Significant dynamic motion

   These are supporting conditions.
   ============================================================ */


static bool verify_fall_event(
    const FallFSM_t *fsm,
    const FallFSM_Input_t *f)
{
    if (fsm->candidate_was_hard_jolt || hard_jolt(f)) return true;

    bool impact_peak = false;
    bool high_rotation = false;
    bool large_tilt = false;
    bool significant_motion = false;


    /* Corroborating acceleration peak */

    if (f->accel_valid && isfinite(f->accel_mag_g))
    {
        if (f->accel_mag_g >= VERIFY_IMPACT_PEAK_G)
        {
            impact_peak = true;
        }
    }


    /* Angular velocity */

    if (f->gyro_valid && isfinite(f->gyro_mag_dps))
    {
        if (f->gyro_mag_dps >=
            GYRO_CORROBORATION_DPS)
        {
            high_rotation = true;
        }
    }


    /* Orientation change */

    if (f->tilt_valid && isfinite(f->tilt_change_deg))
    {
        if (abs_float(f->tilt_change_deg) >=
            TILT_CHANGE_THRESHOLD_DEG)
        {
            large_tilt = true;
        }
    }


    /* Dynamic motion */

    if (f->motion_valid && isfinite(f->motion_rms_g))
    {
        if (f->motion_rms_g >=
            MOTION_CORROBORATION_RMS_G)
        {
            significant_motion = true;
        }
    }


    /* Any corroborating indication passes verification */

    if (impact_peak ||
        high_rotation ||
        large_tilt ||
        significant_motion)
    {
        return true;
    }

    return false;
}


/* ============================================================
   9. UPDATE BMP280 AND MAX30102 SUPPORTING EVIDENCE
   ============================================================ */


static void update_supporting_evidence(
    FallFSM_t *fsm,
    const FallFSM_Input_t *f)
{
    /* BMP280: Compare current altitude with event altitude */

    if (f->altitude_valid && isfinite(f->altitude_m) &&
        fsm->event_altitude_valid)
    {
        if (abs_float(
            f->altitude_m - fsm->event_altitude_m
            ) >= ALTITUDE_CHANGE_SUPPORT_M)
        {
            fsm->altitude_change_observed = true;
        }
    }


    /* MAX30102: Compare BPM with pre-event baseline */

    if (f->pulse_valid &&
        fsm->pulse_baseline_valid &&
        pulse_reading_valid(f->pulse_bpm))
    {
        if (abs_float(
            f->pulse_bpm - fsm->pulse_baseline_bpm
            ) >= PULSE_CHANGE_SUPPORT_BPM)
        {
            fsm->pulse_change_observed = true;
        }
    }
}


/* ============================================================
   10. MAIN FALL FSM UPDATE
   ============================================================ */


void FallFSM_Update(
    FallFSM_t *fsm,
    const FallFSM_Input_t *features,
    uint32_t current_time_ms)
{
    if (fsm == NULL)
        return;


    switch (fsm->current_state)
    {


    /* ========================================================
       STATE 0: NORMAL MONITORING
       ======================================================== */

    case FALL_STATE_MONITORING:
    {
        if (features == NULL)
        {
            fsm->freefall_timer_active = false;
            return;
        }


        /* Update pre-event pulse baseline */

        update_pulse_baseline(fsm, features);


        /* Look for a sudden abnormal movement */

        if (detect_impact_candidate(
                fsm,
                features,
                current_time_ms))
        {
            fsm->freefall_timer_active = false;

            start_fall_verification(
                fsm,
                features,
                current_time_ms
            );
        }

        break;
    }


    /* ========================================================
       STATE 1: IMPACT VERIFICATION
       ======================================================== */

    case FALL_STATE_IMPACT_VERIFY:
    {
        if ((uint32_t)(current_time_ms - fsm->state_enter_ms) >= IMPACT_VERIFY_WINDOW_MS)
        {
            reset_to_monitoring(fsm, current_time_ms);
            break;
        }

        if (features != NULL)
        {
            /* Update supporting sensor information */

            update_supporting_evidence(fsm, features);


            /* Check MPU corroborating evidence */

            if (verify_fall_event(fsm, features))
            {
                enter_state(
                    fsm,
                    FALL_STATE_INACTIVITY_CHECK,
                    current_time_ms
                );

                fsm->still_timer_active = false;
                fsm->motion_timer_active = false;
                fsm->stillness_observed = false;

                fsm->still_since_ms = 0;
                fsm->motion_since_ms = 0;

                break;
            }
        }


        break;
    }


    /* ========================================================
       STATE 2: POST-EVENT INACTIVITY CHECK
       ======================================================== */

    case FALL_STATE_INACTIVITY_CHECK:
    {
        /* Update optional BMP and MAX evidence */

        if (features != NULL)
        {
            update_supporting_evidence(fsm, features);
        }


        /* Maximum waiting time exceeded */

        if ((uint32_t)(current_time_ms -
            fsm->state_enter_ms) >=
            INACTIVITY_TIMEOUT_MS)
        {
            reset_to_monitoring(
                fsm,
                current_time_ms
            );

            break;
        }


        /* Motion data must be valid to evaluate stillness */

        if (features == NULL ||
            !features->motion_valid ||
            !isfinite(features->motion_rms_g) || features->motion_rms_g < 0.0f ||
            (features->gyro_valid && !isfinite(features->gyro_mag_dps)))
        {
            /*
               Missing motion evidence cannot be counted
               as sustained stillness or sustained recovery.
            */

            fsm->still_timer_active = false;
            fsm->motion_timer_active = false;

            break;
        }


        /* -----------------------------------------------
           PERSON IS STATIONARY
           ----------------------------------------------- */

        const bool accel_outside_rest = features->accel_valid &&
            (!isfinite(features->accel_mag_g) ||
             abs_float(features->accel_mag_g - 1.0f) > FALL_REST_ACCEL_TOL_G);
        const float rotation = features->gyro_valid ? abs_float(features->gyro_mag_dps) : 0.0f;
        if (!accel_outside_rest && rotation <= FALL_STILL_GYRO_DPS &&
            features->motion_rms_g <= STILLNESS_ENTER_RMS_G)
        {
            fsm->stillness_observed = true;

            fsm->motion_timer_active = false;


            /* Start stillness timer */

            if (!fsm->still_timer_active)
            {
                fsm->still_since_ms = current_time_ms;

                fsm->still_timer_active = true;
            }
        }


        /* -----------------------------------------------
           PERSON HAS RESUMED MOVEMENT
           ----------------------------------------------- */

        else if (accel_outside_rest || rotation >= FALL_MOVING_GYRO_DPS ||
                 features->motion_rms_g >= STILLNESS_EXIT_RMS_G)
        {
            fsm->still_timer_active = false;


            /*
               Sustained movement indicates recovery.
               It can reject the candidate even when
               prolonged stillness was not observed first.
            */

            if (!fsm->motion_timer_active)
            {
                fsm->motion_since_ms = current_time_ms;

                fsm->motion_timer_active = true;
            }

            else if ((uint32_t)(current_time_ms -
                     fsm->motion_since_ms) >=
                     MOTION_RESUME_DWELL_MS)
            {
                /* Return to normal monitoring */

                reset_to_monitoring(
                    fsm,
                    current_time_ms
                );

                break;
            }
        }


        else
        {
            fsm->motion_timer_active = false;
        }


        /* -----------------------------------------------
           FALL CONFIRMATION
           ----------------------------------------------- */

        if (fsm->still_timer_active)
        {
            if ((uint32_t)(current_time_ms -
                fsm->still_since_ms) >=
                POST_IMPACT_STILLNESS_MS)
            {
                enter_state(
                    fsm,
                    FALL_STATE_ALERT_ACTIVE,
                    current_time_ms
                );

                fsm->confirmation_timestamp_ms =
                    current_time_ms;
                fsm->last_confirmed_event_ms = fsm->event_timestamp_ms;
                fsm->last_confirmed_event_valid = true;

                fsm->still_timer_active = false;
                fsm->motion_timer_active = false;
            }
        }

        break;
    }


    /* ========================================================
       STATE 3: FALL CONFIRMED / ALERT ACTIVE
       ======================================================== */

    case FALL_STATE_ALERT_ACTIVE:
    {
        /*
           Alert is latched.

           It must NOT be cleared by activity changes
           or normal sensor readings.
        */

        if (features != NULL &&
            features->alert_acknowledged)
        {
            reset_to_monitoring(
                fsm,
                current_time_ms
            );
        }

        break;
    }


    /* ========================================================
       INVALID STATE: RESET
       ======================================================== */

    default:
    {
        reset_to_monitoring(
            fsm,
            current_time_ms
        );

        break;
    }

    }
}


/* ============================================================
   11. GET CURRENT FSM OUTPUT
   ============================================================ */


FallFSM_Output_t FallFSM_GetOutput(
    const FallFSM_t *fsm)
{
    FallFSM_Output_t output;


    /* Default output */

    output.state = FALL_STATE_MONITORING;

    output.alert_active = false;

    output.event_timestamp_ms = 0;
    output.confirmation_timestamp_ms = 0;

    output.pulse_change_observed = false;
    output.altitude_change_observed = false;


    if (fsm == NULL)
        return output;


    output.state = fsm->current_state;

    output.alert_active =
        (fsm->current_state == FALL_STATE_ALERT_ACTIVE);

    output.event_timestamp_ms =
        fsm->event_timestamp_ms;

    output.confirmation_timestamp_ms =
        fsm->confirmation_timestamp_ms;

    output.pulse_change_observed =
        fsm->pulse_change_observed;

    output.altitude_change_observed =
        fsm->altitude_change_observed;


    return output;
}


void FallFSM_Publish(const FallFSM_t *fsm, Classification_t *classification)
{
    if (classification == NULL)
        return;

    classification->fall_state = fsm != NULL ? fsm->current_state : FALL_STATE_MONITORING;
    classification->fall_event_valid = fsm != NULL && fsm->last_confirmed_event_valid;
    classification->fall_event_ms = classification->fall_event_valid
        ? fsm->last_confirmed_event_ms : 0U;
}


/* ============================================================
   12. STATE NAME CONVERSION
   ============================================================ */


const char* FallFSM_StateName(Fall_State_t state)
{
    switch (state)
    {
        case FALL_STATE_MONITORING:
            return "NORMAL";

        case FALL_STATE_IMPACT_VERIFY:
            return "SUSPECTED FALL";

        case FALL_STATE_INACTIVITY_CHECK:
            return "POST-EVENT MONITOR";

        case FALL_STATE_ALERT_ACTIVE:
            return "FALL CONFIRMED";

        default:
            return "UNKNOWN";
    }
}
