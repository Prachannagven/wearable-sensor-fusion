#ifndef ACTIVITY_FSM_H
#define ACTIVITY_FSM_H

#include "app_types.h"

/* =========================================
   INPUT FEATURES FROM OTHER MODULES
   ========================================= */

typedef struct
{
    float accel_rms_g;       /* RMS of gravity-removed acceleration over the window. */
    float impact_peak_g;    /* Peak gravity-removed acceleration over the window. */

    float cadence_spm;

    float altitude_rate_mps; /* Positive for ascent. */

    float direction_score;   /* Normalized to [-1, 1], positive for forward. */

    /* Data validity flags */

    bool accel_valid;
    bool impact_valid;
    bool cadence_valid;
    bool altitude_valid;
    bool direction_valid;
    bool stillness_blocked;     /* Rotation, variance or fresh steps veto stillness. */
    bool stair_evidence_failed; /* Step count or height per step veto stairs. */

} ActivityFeatures_t;


/* =========================================
   FSM OUTPUT
   ========================================= */

typedef struct
{
    Activity_State_t state;
    Movement_Direction_t direction;

    float confidence;
    float direction_confidence;

} ActivityFSM_Output_t;


/* =========================================
   FSM INTERNAL VARIABLES
   ========================================= */

typedef struct
{
    /* Current and pending activity */

    Activity_State_t current_state;
    Activity_State_t pending_state;

    /* Current and pending direction */

    Movement_Direction_t current_direction;
    Movement_Direction_t pending_direction;

    /* Timing variables for dwell */

    uint32_t pending_since_ms;
    uint32_t direction_pending_since_ms;
    uint32_t invalid_since_ms;

    /* Flags */

    bool pending_valid;
    bool direction_pending_valid;
    bool invalid_timer_active;

    /* Confidence values */

    float confidence;
    float direction_confidence;

} ActivityFSM_t;


/* =========================================
   FUNCTION DECLARATIONS
   ========================================= */

/* Initialize FSM */
void ActivityFSM_Init(ActivityFSM_t *fsm);


/* Update with a fresh activity window. Use a wrapping monotonic millisecond
 * clock. Pass NULL or clear the corresponding flags when inputs expire. */
void ActivityFSM_Update(
    ActivityFSM_t *fsm,
    const ActivityFeatures_t *features,
    uint32_t current_time_ms
);


/* Retrieve current FSM output */
ActivityFSM_Output_t ActivityFSM_GetOutput(
    const ActivityFSM_t *fsm
);


/* Copy the activity, direction, and confidence into a shared snapshot.
 * The caller sets the snapshot timestamp. */
void ActivityFSM_Publish(const ActivityFSM_t *fsm, Classification_t *classification);

/* Convert state/direction to readable strings */
const char* ActivityFSM_StateName(Activity_State_t state);

const char* ActivityFSM_DirectionName(Movement_Direction_t direction);

#endif /* ACTIVITY_FSM_H */
