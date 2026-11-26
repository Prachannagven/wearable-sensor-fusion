
#ifndef ACTIVITY_FSM_H
#define ACTIVITY_FSM_H

#include <stdint.h>
#include <stdbool.h>

/* =========================================
   1. ACTIVITY STATE DEFINITIONS
   ========================================= */

typedef enum
{
    ACT_UNKNOWN = 0,
    ACT_STANDING_STILL,
    ACT_WALKING,
    ACT_WALKING_UPSTAIRS,
    ACT_WALKING_DOWNSTAIRS,
    ACT_RUNNING

} ActivityState_t;


/* =========================================
   2. DIRECTION DEFINITIONS
   ========================================= */

typedef enum
{
    DIR_UNKNOWN = 0,
    DIR_FORWARD,
    DIR_BACKWARD

} Direction_t;


/* =========================================
   3. INPUT FEATURES FROM OTHER MODULES
   ========================================= */

typedef struct
{
    float accel_rms_g;
    float impact_peak_g;

    float cadence_spm;

    float altitude_rate_mps;

    float direction_score;

    /* Data validity flags */

    bool accel_valid;
    bool impact_valid;
    bool cadence_valid;
    bool altitude_valid;
    bool direction_valid;

} ActivityFeatures_t;


/* =========================================
   4. FSM OUTPUT
   ========================================= */

typedef struct
{
    ActivityState_t state;
    Direction_t direction;

    float confidence;
    float direction_confidence;

} ActivityFSM_Output_t;


/* =========================================
   5. FSM INTERNAL VARIABLES
   ========================================= */

typedef struct
{
    /* Current and pending activity */

    ActivityState_t current_state;
    ActivityState_t pending_state;

    /* Current and pending direction */

    Direction_t current_direction;
    Direction_t pending_direction;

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
   6. FUNCTION DECLARATIONS
   ========================================= */

/* Initialize FSM */
void ActivityFSM_Init(ActivityFSM_t *fsm);


/* Process sensor features and update state */
void ActivityFSM_Update(
    ActivityFSM_t *fsm,
    const ActivityFeatures_t *features,
    uint32_t current_time_ms
);


/* Retrieve current FSM output */
ActivityFSM_Output_t ActivityFSM_GetOutput(
    const ActivityFSM_t *fsm
);


/* Convert state/direction to readable strings */
const char* ActivityFSM_StateName(ActivityState_t state);

const char* ActivityFSM_DirectionName(Direction_t direction);

#endif /* ACTIVITY_FSM_H */
