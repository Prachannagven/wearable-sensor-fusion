
#include "classification/activity_fsm.h"
#include <math.h>
#include <stddef.h>


/* ============================================================
   1. CONFIGURATION AND THRESHOLDS

   These are initial experimental values.
   Tune them using actual sensor readings.

   accel_rms_g  : Dynamic acceleration RMS in g (gravity removed)
   impact_peak_g: Peak dynamic acceleration in g
   cadence_spm  : Steps per minute
   altitude_rate_mps: Positive = ascending, negative = descending
   direction_score: Normalized value from -1 to +1
   ============================================================ */


/* ---------- STILLNESS THRESHOLDS ---------- */

static const float STILL_ACCEL_ENTER = 0.08f;
static const float STILL_ACCEL_EXIT  = 0.12f;

static const float STILL_CADENCE_ENTER = 8.0f;
static const float STILL_CADENCE_EXIT  = 15.0f;


/* ---------- WALKING THRESHOLDS ---------- */

static const float WALK_CADENCE_ENTER = 35.0f;
static const float WALK_CADENCE_EXIT  = 25.0f;

static const float GAIT_ACCEL_MIN = 0.04f;


/* ---------- RUNNING THRESHOLDS ---------- */

static const float RUN_CADENCE_ENTER = 120.0f;
static const float RUN_CADENCE_EXIT  = 105.0f;

static const float RUN_IMPACT_ENTER = 0.45f;
static const float RUN_IMPACT_EXIT  = 0.35f;


/* ---------- ALTITUDE THRESHOLDS ---------- */

static const float LEVEL_ALTITUDE_MAX  = 0.05f;
static const float LEVEL_ALTITUDE_EXIT = 0.08f;

static const float STAIR_ALTITUDE_ENTER = 0.12f;
static const float STAIR_ALTITUDE_EXIT  = 0.07f;


/* ---------- DIRECTION THRESHOLDS ---------- */

static const float DIR_ENTER_THRESHOLD = 0.35f;
static const float DIR_EXIT_THRESHOLD  = 0.20f;


/* ---------- DWELL TIMES ---------- */

static const uint32_t ACTIVITY_DWELL_MS = 1000;
static const uint32_t UNKNOWN_DWELL_MS = 800;

static const uint32_t DIRECTION_DWELL_MS = 500;

static const uint32_t INVALID_TIMEOUT_MS = 1000;


/* ============================================================
   2. HELPER FUNCTIONS
   ============================================================ */

static float abs_float(float x)
{
    return (x < 0.0f) ? -x : x;
}


static float clamp_float(float x, float min, float max)
{
    if (x < min)
        return min;

    if (x > max)
        return max;

    return x;
}


static float min_float(float a, float b)
{
    return (a < b) ? a : b;
}


/* Normalize a value between 0 and 1 */

static float normalize_float(float value,
                             float lower,
                             float upper)
{
    if (upper <= lower)
        return 0.0f;

    return clamp_float(
        (value - lower) / (upper - lower),
        0.0f,
        1.0f
    );
}


/* ============================================================
   3. FSM INITIALIZATION
   ============================================================ */

void ActivityFSM_Init(ActivityFSM_t *fsm)
{
    if (fsm == NULL)
        return;

    fsm->current_state = ACT_UNKNOWN;
    fsm->pending_state = ACT_UNKNOWN;

    fsm->current_direction = DIR_UNKNOWN;
    fsm->pending_direction = DIR_UNKNOWN;

    fsm->pending_since_ms = 0;
    fsm->direction_pending_since_ms = 0;
    fsm->invalid_since_ms = 0;

    fsm->pending_valid = false;
    fsm->direction_pending_valid = false;
    fsm->invalid_timer_active = false;

    fsm->confidence = 0.0f;
    fsm->direction_confidence = 0.0f;
}


/* ============================================================
   4. ACTIVITY CLASSIFICATION

   Uses numerical features to determine the candidate state.

   Classification order:
   1. Stillness
   2. Running
   3. Walking / stairs
   4. Unknown
   ============================================================ */

static Activity_State_t classify_activity(
    const ActivityFSM_t *fsm,
    const ActivityFeatures_t *f)
{
    float accel;
    float cadence;
    float altitude;

    float still_accel_limit;
    float still_cadence_limit;

    float run_cadence_limit;
    float run_impact_limit;

    float walk_cadence_limit;

    bool was_still;
    bool was_walking;
    bool was_running;

    accel = f->accel_rms_g;
    cadence = f->cadence_spm;
    altitude = f->altitude_rate_mps;

    was_still =
        (fsm->current_state == ACT_STANDING_STILL);

    was_walking =
        (fsm->current_state == ACT_WALKING ||
         fsm->current_state == ACT_WALKING_UPSTAIRS ||
         fsm->current_state == ACT_WALKING_DOWNSTAIRS);

    was_running =
        (fsm->current_state == ACT_RUNNING);


    /* ------------------------------------------------
       STEP 1: STILLNESS DETECTION
       ------------------------------------------------ */

    if (was_still)
    {
        still_accel_limit = STILL_ACCEL_EXIT;
        still_cadence_limit = STILL_CADENCE_EXIT;
    }
    else
    {
        still_accel_limit = STILL_ACCEL_ENTER;
        still_cadence_limit = STILL_CADENCE_ENTER;
    }

    if (accel <= still_accel_limit &&
        cadence <= still_cadence_limit)
    {
        return ACT_STANDING_STILL;
    }


    /* ------------------------------------------------
       STEP 2: RUNNING DETECTION

       Running requires BOTH:
       - Higher step cadence
       - Higher impact magnitude

       Existing running state uses lower exit thresholds.
       ------------------------------------------------ */

    run_cadence_limit =
        was_running ? RUN_CADENCE_EXIT : RUN_CADENCE_ENTER;

    run_impact_limit =
        was_running ? RUN_IMPACT_EXIT : RUN_IMPACT_ENTER;

    if (cadence >= run_cadence_limit)
    {
        if (f->impact_valid && isfinite(f->impact_peak_g) &&
            f->impact_peak_g >= run_impact_limit)
        {
            return ACT_RUNNING;
        }

        /* High cadence without impact confirmation
           should not automatically become walking. */

        if (cadence >= RUN_CADENCE_ENTER)
            return ACT_UNKNOWN;
    }


    /* ------------------------------------------------
       STEP 3: GAIT DETECTION
       ------------------------------------------------ */

    walk_cadence_limit =
        was_walking ? WALK_CADENCE_EXIT : WALK_CADENCE_ENTER;

    if (cadence < walk_cadence_limit ||
        accel < GAIT_ACCEL_MIN)
    {
        return ACT_UNKNOWN;
    }


    /* ------------------------------------------------
       STEP 4: STAIR / LEVEL WALKING CLASSIFICATION

       Altitude distinguishes stairs from walking when available.
       ------------------------------------------------ */

    if (!f->altitude_valid || !isfinite(altitude))
        return ACT_WALKING;


    /* Hysteresis for existing upstairs state */

    if (fsm->current_state == ACT_WALKING_UPSTAIRS)
    {
        if (altitude >= STAIR_ALTITUDE_EXIT)
            return ACT_WALKING_UPSTAIRS;
    }


    /* Hysteresis for existing downstairs state */

    if (fsm->current_state == ACT_WALKING_DOWNSTAIRS)
    {
        if (altitude <= -STAIR_ALTITUDE_EXIT)
            return ACT_WALKING_DOWNSTAIRS;
    }


    /* Hysteresis for existing level walking state */

    if (fsm->current_state == ACT_WALKING)
    {
        if (abs_float(altitude) <= LEVEL_ALTITUDE_EXIT)
            return ACT_WALKING;
    }


    /* New upward movement */

    if (altitude >= STAIR_ALTITUDE_ENTER)
    {
        return ACT_WALKING_UPSTAIRS;
    }


    /* New downward movement */

    if (altitude <= -STAIR_ALTITUDE_ENTER)
    {
        return ACT_WALKING_DOWNSTAIRS;
    }


    /* New level walking */

    if (abs_float(altitude) <= LEVEL_ALTITUDE_MAX)
    {
        return ACT_WALKING;
    }


    /* Altitude trend is ambiguous */

    return ACT_UNKNOWN;
}


/* ============================================================
   5. ACTIVITY CONFIDENCE CALCULATION

   Confidence is a heuristic score from 0 to 1.
   It is NOT a statistically calibrated probability.
   ============================================================ */

static float calculate_confidence(
    Activity_State_t state,
    const ActivityFeatures_t *f)
{
    float score1;
    float score2;

    switch (state)
    {
        case ACT_STANDING_STILL:

            score1 = 1.0f - normalize_float(
                f->accel_rms_g,
                STILL_ACCEL_ENTER,
                STILL_ACCEL_EXIT
            );

            score2 = 1.0f - normalize_float(
                f->cadence_spm,
                STILL_CADENCE_ENTER,
                STILL_CADENCE_EXIT
            );

            return min_float(score1, score2);


        case ACT_WALKING:

            score1 = normalize_float(
                f->cadence_spm,
                WALK_CADENCE_ENTER,
                RUN_CADENCE_ENTER
            );
            if (!f->altitude_valid || !isfinite(f->altitude_rate_mps))
                return score1;

            score2 = 1.0f - normalize_float(
                abs_float(f->altitude_rate_mps),
                0.0f,
                LEVEL_ALTITUDE_EXIT
            );

            return min_float(score1, score2);


        case ACT_WALKING_UPSTAIRS:
        case ACT_WALKING_DOWNSTAIRS:

            score1 = normalize_float(
                f->cadence_spm,
                WALK_CADENCE_ENTER,
                RUN_CADENCE_ENTER
            );

            score2 = normalize_float(
                abs_float(f->altitude_rate_mps),
                STAIR_ALTITUDE_ENTER,
                STAIR_ALTITUDE_ENTER + 0.30f
            );

            return min_float(score1, score2);


        case ACT_RUNNING:

            if (!f->impact_valid)
                return 0.0f;

            score1 = normalize_float(
                f->cadence_spm,
                RUN_CADENCE_EXIT,
                RUN_CADENCE_ENTER
            );

            score2 = normalize_float(
                f->impact_peak_g,
                RUN_IMPACT_EXIT,
                RUN_IMPACT_ENTER
            );

            return min_float(score1, score2);


        default:
            return 0.0f;
    }
}


/* ============================================================
   6. DIRECTION CLASSIFICATION

   Direction is determined independently of activity type.

   Positive score = Forward
   Negative score = Backward

   Only walking and running have a forward/backward direction.
   ============================================================ */

static Movement_Direction_t classify_direction(
    const ActivityFSM_t *fsm,
    const ActivityFeatures_t *f)
{
    float score;

    score = f->direction_score;


    /* Direction applies only to walking and running */

    if (fsm->current_state != ACT_WALKING &&
        fsm->current_state != ACT_RUNNING)
    {
        return DIR_UNKNOWN;
    }


    if (!f->direction_valid)
        return DIR_UNKNOWN;


    /* Reject scores outside the agreed normalized range */

    if (!isfinite(score) || score < -1.0f || score > 1.0f)
        return DIR_UNKNOWN;


    /* Retain existing direction using exit threshold */

    if (fsm->current_direction == DIR_FORWARD &&
        score >= DIR_EXIT_THRESHOLD)
    {
        return DIR_FORWARD;
    }

    if (fsm->current_direction == DIR_BACKWARD &&
        score <= -DIR_EXIT_THRESHOLD)
    {
        return DIR_BACKWARD;
    }


    /* New direction requires stronger evidence */

    if (score >= DIR_ENTER_THRESHOLD)
        return DIR_FORWARD;

    if (score <= -DIR_ENTER_THRESHOLD)
        return DIR_BACKWARD;


    /* Insufficient directional evidence */

    return DIR_UNKNOWN;
}


/* ============================================================
   7. DIRECTION STATE UPDATE

   Direction has its own dwell timer.
   ============================================================ */

static void update_direction(
    ActivityFSM_t *fsm,
    const ActivityFeatures_t *f,
    uint32_t now_ms)
{
    Movement_Direction_t candidate;

    if (fsm->current_state != ACT_WALKING &&
        fsm->current_state != ACT_RUNNING)
    {
        fsm->current_direction = DIR_UNKNOWN;
        fsm->direction_pending_valid = false;
        fsm->direction_confidence = 0.0f;

        return;
    }


    candidate = classify_direction(fsm, f);


    /* Candidate and current direction match */

    if (candidate == fsm->current_direction)
    {
        fsm->direction_pending_valid = false;

        if (candidate == DIR_UNKNOWN)
        {
            fsm->direction_confidence = 0.0f;
        }
        else
        {
            fsm->direction_confidence =
                normalize_float(
                    abs_float(f->direction_score),
                    DIR_ENTER_THRESHOLD,
                    1.0f
                );
        }

        return;
    }


    /* Start tracking a new direction */

    if (!fsm->direction_pending_valid ||
        fsm->pending_direction != candidate)
    {
        fsm->pending_direction = candidate;

        fsm->direction_pending_since_ms = now_ms;

        fsm->direction_pending_valid = true;

        return;
    }


    /* Confirm direction after dwell time */

    if ((uint32_t)(now_ms -
        fsm->direction_pending_since_ms) >=
        DIRECTION_DWELL_MS)
    {
        fsm->current_direction = candidate;

        fsm->direction_pending_valid = false;

        if (candidate == DIR_UNKNOWN)
        {
            fsm->direction_confidence = 0.0f;
        }
        else
        {
            fsm->direction_confidence =
                normalize_float(
                    abs_float(f->direction_score),
                    DIR_ENTER_THRESHOLD,
                    1.0f
                );
        }
    }
}


/* ============================================================
   8. MAIN ACTIVITY FSM UPDATE

   This function is called periodically with the
   latest processed sensor features.
   ============================================================ */

void ActivityFSM_Update(
    ActivityFSM_t *fsm,
    const ActivityFeatures_t *features,
    uint32_t current_time_ms)
{
    Activity_State_t candidate;

    uint32_t required_dwell;


    if (fsm == NULL)
        return;


    /* ------------------------------------------------
       STEP 1: CHECK FEATURE VALIDITY

       Acceleration and cadence are essential for
       identifying stillness and gait.
       ------------------------------------------------ */

    if (features == NULL ||
        !features->accel_valid ||
        !features->cadence_valid ||
        !isfinite(features->accel_rms_g) || features->accel_rms_g < 0.0f ||
        !isfinite(features->cadence_spm) || features->cadence_spm < 0.0f)
    {
        if (!fsm->invalid_timer_active)
        {
            fsm->invalid_since_ms = current_time_ms;
            fsm->invalid_timer_active = true;
        }

        fsm->pending_valid = false;
        fsm->direction_pending_valid = false;

        fsm->current_direction = DIR_UNKNOWN;
        fsm->direction_confidence = 0.0f;
        fsm->confidence = 0.0f;

        /* Return to UNKNOWN if data remains unavailable */

        if ((uint32_t)(current_time_ms -
            fsm->invalid_since_ms) >= INVALID_TIMEOUT_MS)
        {
            fsm->current_state = ACT_UNKNOWN;
            fsm->pending_state = ACT_UNKNOWN;
        }

        return;
    }


    /* Valid features have returned */

    fsm->invalid_timer_active = false;


    /* ------------------------------------------------
       STEP 2: DETERMINE CANDIDATE ACTIVITY
       ------------------------------------------------ */

    candidate = classify_activity(fsm, features);


    /* ------------------------------------------------
       STEP 3: CHECK WHETHER STATE HAS CHANGED
       ------------------------------------------------ */

    if (candidate == fsm->current_state)
    {
        /* No transition required */

        fsm->pending_valid = false;

        fsm->confidence =
            calculate_confidence(candidate, features);
    }

    else
    {
        /* Unknown has a separate dwell time */

        required_dwell =
            (candidate == ACT_UNKNOWN) ?
            UNKNOWN_DWELL_MS :
            ACTIVITY_DWELL_MS;


        /* New candidate state detected */

        if (!fsm->pending_valid ||
            fsm->pending_state != candidate)
        {
            fsm->pending_state = candidate;

            fsm->pending_since_ms = current_time_ms;

            fsm->pending_valid = true;
        }


        /* Candidate has remained stable long enough */

        else if ((uint32_t)(current_time_ms -
                 fsm->pending_since_ms) >= required_dwell)
        {
            /* Confirm transition */

            fsm->current_state = candidate;

            fsm->pending_valid = false;


            /* Reset direction when activity changes */

            fsm->current_direction = DIR_UNKNOWN;

            fsm->direction_pending_valid = false;

            fsm->direction_confidence = 0.0f;


            /* Update confidence */

            fsm->confidence =
                calculate_confidence(candidate, features);
        }
    }


    /* ------------------------------------------------
       STEP 4: UPDATE DIRECTION INDEPENDENTLY
       ------------------------------------------------ */

    update_direction(fsm, features, current_time_ms);
}


/* ============================================================
   9. GET FSM OUTPUT
   ============================================================ */

ActivityFSM_Output_t ActivityFSM_GetOutput(
    const ActivityFSM_t *fsm)
{
    ActivityFSM_Output_t output;

    output.state = ACT_UNKNOWN;
    output.direction = DIR_UNKNOWN;

    output.confidence = 0.0f;
    output.direction_confidence = 0.0f;


    if (fsm == NULL)
        return output;


    output.state = fsm->current_state;

    output.direction = fsm->current_direction;

    output.confidence = fsm->confidence;

    output.direction_confidence =
        fsm->direction_confidence;


    return output;
}

void ActivityFSM_Publish(const ActivityFSM_t *fsm, Classification_t *classification)
{
    if (classification == NULL)
        return;

    const ActivityFSM_Output_t output = ActivityFSM_GetOutput(fsm);
    classification->activity = output.state;
    classification->direction = output.direction;
    classification->confidence_pct =
        (uint8_t)(100.0f * output.confidence + 0.5f);
}


/* ============================================================
   10. STATE NAME CONVERSION
   ============================================================ */

const char* ActivityFSM_StateName(Activity_State_t state)
{
    switch (state)
    {
        case ACT_STANDING_STILL:
            return "STILL";

        case ACT_WALKING:
            return "LEVEL WALKING";

        case ACT_WALKING_UPSTAIRS:
            return "STAIRS UP";

        case ACT_WALKING_DOWNSTAIRS:
            return "STAIRS DOWN";

        case ACT_RUNNING:
            return "RUNNING";

        case ACT_UNKNOWN:
        default:
            return "UNKNOWN";
    }
}


/* ============================================================
   11. DIRECTION NAME CONVERSION
   ============================================================ */

const char* ActivityFSM_DirectionName(Movement_Direction_t direction)
{
    switch (direction)
    {
        case DIR_FORWARD:
            return "FORWARD";

        case DIR_BACKWARD:
            return "BACKWARD";

        case DIR_UNKNOWN:
        default:
            return "UNKNOWN";
    }
}
