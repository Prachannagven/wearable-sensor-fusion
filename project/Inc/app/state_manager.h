#ifndef STATE_MANAGER_H
#define STATE_MANAGER_H
#include "app_types.h"
#include "classification/activity_fsm.h"
#include "classification/direction_estimation.h"
#include "classification/fall_fsm.h"
#include "signal-processing/altitude.h"
#include "signal-processing/feature_extraction.h"
#include "signal-processing/heart_rate.h"
#include "signal-processing/step_detection.h"

typedef struct {
    SystemState_t state;
    ImuFilter_t imu;
    FeatureWindow_t window;
    StepDetector_t steps;
    Altitude_t altitude;
    HeartRateEstimator_t heart;
    ActivityFSM_t activity;
    DirectionEstimator_t direction;
    FallFSM_t fall;
    Ema fall_motion_power;
    Ema fall_accel_baseline[3];
    Vec3f_t event_gravity;
    uint32_t pose_reference_ms;
    bool have_event_gravity;
} StateManager_t;

/* All methods run in the same foreground context. Each sample is submitted once. */
void StateManager_Init(StateManager_t *s);
void StateManager_Imu(StateManager_t *s, const IMU_Data_t *imu);
void StateManager_FallIdle(StateManager_t *s, uint32_t now, bool acknowledge);
void StateManager_Barometer(StateManager_t *s, const BMP280_Data_t *bmp);
void StateManager_Ppg(StateManager_t *s, const PPG_Data_t *ppg, bool contact);
void StateManager_Features(StateManager_t *s, uint32_t now);
void StateManager_Classify(StateManager_t *s, uint32_t now);
SystemState_t StateManager_Snapshot(const StateManager_t *s, uint32_t now);
#endif
