#ifndef FALL_FSM_H
#define FALL_FSM_H

#include "app_types.h"

/* =========================================
   INPUT FEATURES FROM OTHER MODULES
   ========================================= */

typedef struct
{
    /* Fast inertial evidence and a separate motion window. */

    float accel_mag_g;       /* Fast total acceleration magnitude, including gravity. */
    float jerk_g_per_s;      /* Rate of change of the fast magnitude. Either sign is accepted. */
    float gyro_mag_dps;
    float tilt_change_deg;   /* Angle change relative to the pose around event onset. */
    float motion_rms_g;      /* RMS of gravity-removed acceleration over a recent window. */

    /* BMP280 */

    float altitude_m;

    /* MAX30102 */

    float pulse_bpm;


    /* Data validity flags */

    bool accel_valid;
    bool jerk_valid;
    bool gyro_valid;
    bool tilt_valid;
    bool motion_valid;
    bool altitude_valid;
    bool pulse_valid;


    /* Application input */

    bool alert_acknowledged;

} FallFSM_Input_t;


/* =========================================
   FSM OUTPUT
   ========================================= */

typedef struct
{
    Fall_State_t state;

    bool alert_active;

    uint32_t event_timestamp_ms;
    uint32_t confirmation_timestamp_ms;

    /* Supporting sensor indications */

    bool pulse_change_observed;
    bool altitude_change_observed;

} FallFSM_Output_t;


/* =========================================
   FSM INTERNAL VARIABLES
   ========================================= */

typedef struct
{
    Fall_State_t current_state;

    uint32_t possible_count, confirmed_count, rejected_count;
    uint32_t state_enter_ms;
    uint32_t event_timestamp_ms;
    uint32_t confirmation_timestamp_ms;
    uint32_t last_confirmed_event_ms;
    bool last_confirmed_event_valid;


    /* Freefall timing */

    uint32_t freefall_since_ms;
    bool freefall_timer_active;


    /* Post-event stillness timing */

    uint32_t still_since_ms;
    bool still_timer_active;
    bool stillness_observed;


    /* Movement resumption timing */

    uint32_t motion_since_ms;
    bool motion_timer_active;


    /* Impact verification */

    bool candidate_was_high_impact;


    /* BMP280 reference */

    float event_altitude_m;
    bool event_altitude_valid;


    /* MAX30102 reference */

    float pulse_baseline_bpm;
    bool pulse_baseline_valid;


    /* Supporting evidence flags */

    bool pulse_change_observed;
    bool altitude_change_observed;

} FallFSM_t;


/* =========================================
   FUNCTION DECLARATIONS
   ========================================= */

void FallFSM_Init(FallFSM_t *fsm);


/* Update on a wrapping monotonic millisecond clock at the fast IMU cadence.
 * Clear validity flags for unavailable or stale evidence. Pass NULL on
 * a missing update, or pass a record with only alert_acknowledged set. */
void FallFSM_Update(
    FallFSM_t *fsm,
    const FallFSM_Input_t *features,
    uint32_t current_time_ms
);


FallFSM_Output_t FallFSM_GetOutput(
    const FallFSM_t *fsm
);


/* Copy the fall state and most recent confirmed event into a shared snapshot.
 * The caller sets the snapshot timestamp. The event survives acknowledgment. */
void FallFSM_Publish(const FallFSM_t *fsm, Classification_t *classification);

const char* FallFSM_StateName(Fall_State_t state);


#endif /* FALL_FSM_H */
