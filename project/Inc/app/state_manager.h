#ifndef APP_STATE_MANAGER_H
#define APP_STATE_MANAGER_H
#include "algorithms/activity_fsm.h"
#include "algorithms/altitude.h"
#include "algorithms/fall_fsm.h"
#include "algorithms/feature_extraction.h"
#include "algorithms/heart_rate.h"

typedef struct {
    SystemState state;
    Orientation orientation;
    MotionFeatures features;
    StepDetector steps;
    Altitude altitude;
    HeartRate heart;
    ActivityFsm activity;
    FallFsm fall;
    Vec3 gyro_sum, gyro_bias;
    uint32_t calibration_start, calibration_count, last_pressure_ms, last_bpm_update;
    float pressure_sum, last_pressure;
    uint32_t pressure_count;
    bool calibrated;
} StateManager;
void state_imu(StateManager *s, const ImuSample *sample);
void state_baro(StateManager *s, const BaroSample *sample);
void state_ppg(StateManager *s, const PpgSample *sample);
void state_update(StateManager *s, const GpsFix *gps, bool display, uint32_t now, bool classify);
#endif
