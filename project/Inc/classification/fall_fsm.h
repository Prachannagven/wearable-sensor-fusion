#ifndef FALL_FSM_H
#define FALL_FSM_H

#include <stdint.h>
#include <stdbool.h>


/* =========================================
   1. FALL DETECTION STATES
   ========================================= */

typedef enum
{
    FALL_STATE_MONITORING = 0,
    FALL_STATE_IMPACT_VERIFY,
    FALL_STATE_INACTIVITY_CHECK,
    FALL_STATE_ALERT_ACTIVE

} FallState_t;


/* =========================================
   2. INPUT FEATURES FROM OTHER MODULES
   ========================================= */

typedef struct
{
    /* MPU6050 features */

    float accel_mag_g;
    float jerk_g_per_s;
    float gyro_mag_dps;
    float tilt_change_deg;
    float motion_rms_g;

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
   3. FSM OUTPUT
   ========================================= */

typedef struct
{
    FallState_t state;

    bool alert_active;

    uint32_t event_timestamp_ms;
    uint32_t confirmation_timestamp_ms;

    /* Supporting sensor indications */

    bool pulse_change_observed;
    bool altitude_change_observed;

} FallFSM_Output_t;


/* =========================================
   4. FSM INTERNAL VARIABLES
   ========================================= */

typedef struct
{
    FallState_t current_state;

    uint32_t state_enter_ms;
    uint32_t event_timestamp_ms;
    uint32_t confirmation_timestamp_ms;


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
   5. FUNCTION DECLARATIONS
   ========================================= */

void FallFSM_Init(FallFSM_t *fsm);


void FallFSM_Update(
    FallFSM_t *fsm,
    const FallFSM_Input_t *features,
    uint32_t current_time_ms
);


FallFSM_Output_t FallFSM_GetOutput(
    const FallFSM_t *fsm
);


const char* FallFSM_StateName(FallState_t state);


#endif /* FALL_FSM_H */
