#include "app/state_manager.h"
#include "thresholds.h"
#include <math.h>

void state_imu(StateManager *s, const ImuSample *sample)
{
    if (!sample->time.valid) return;
    uint32_t now = sample->time.ms;
    if (!s->calibrated) {
        bool stationary = vector_length(sample->gyro) < CALIBRATION_GYRO_DPS &&
                          fabsf(vector_length(sample->accel) - 1.0f) < CALIBRATION_GRAVITY_ERROR_G;
        if (!stationary || (s->orientation.time.valid && now - s->orientation.time.ms >= IMU_STALE_MS)) {
            s->calibration_count = s->pressure_count = 0u;
            s->gyro_sum = (Vec3){0};
            s->pressure_sum = 0.0f;
        }
        if (stationary) {
            if (!s->calibration_count) s->calibration_start = now;
            s->gyro_sum.x += sample->gyro.x;
            s->gyro_sum.y += sample->gyro.y;
            s->gyro_sum.z += sample->gyro.z;
            ++s->calibration_count;
            if (now - s->calibration_start >= CALIBRATION_MS &&
                s->calibration_count >= CALIBRATION_MIN_SAMPLES) {
                float n = (float)s->calibration_count;
                s->gyro_bias = (Vec3){s->gyro_sum.x / n, s->gyro_sum.y / n, s->gyro_sum.z / n};
                if (s->pressure_count) {
                    s->altitude.reference_pa = s->pressure_sum / (float)s->pressure_count;
                }
                s->calibrated = true;
                s->orientation.time.valid = false;
            }
        }
        orientation_update(&s->orientation, sample);
        return;
    }

    ImuSample corrected = *sample;
    corrected.gyro.x -= s->gyro_bias.x;
    corrected.gyro.y -= s->gyro_bias.y;
    corrected.gyro.z -= s->gyro_bias.z;
    orientation_update(&s->orientation, &corrected);
    features_push(&s->features, &corrected, &s->orientation, &s->steps);
    fall_update(&s->fall, now, true, s->orientation.magnitude, s->features.jerk,
                s->orientation.gyro_magnitude, s->orientation.pitch, s->orientation.roll);
}

void state_baro(StateManager *s, const BaroSample *sample)
{
    if (!sample->time.valid) return;
    s->last_pressure_ms = sample->time.ms;
    s->last_pressure = sample->pressure_pa;
    if (s->calibrated) {
        altitude_update(&s->altitude, sample, s->steps.count);
    } else if (s->calibration_count) {
        s->pressure_sum += sample->pressure_pa;
        ++s->pressure_count;
    }
}

void state_ppg(StateManager *s, const PpgSample *sample)
{
    heart_update(&s->heart, sample);
}

void state_update(StateManager *s, const GpsFix *gps, bool display, uint32_t now, bool classify)
{
    SystemState *out = &s->state;
    out->ms = now;
    ++out->sequence;
    bool imu_fresh = s->orientation.time.valid && now - s->orientation.time.ms < IMU_STALE_MS;
    if (!imu_fresh) {
        fall_update(&s->fall, now, false, 0, 0, 0, 0, 0);
        s->features.valid = false;
    }
    out->motion_valid = imu_fresh && s->calibrated;
    out->altitude_valid = s->altitude.valid && now - s->last_pressure_ms < BARO_STALE_MS;
    heart_expire(&s->heart, now);
    if (now - s->last_bpm_update >= 1000u) {
        out->bpm = s->heart.bpm;
        s->last_bpm_update = now;
        out->heart_valid = s->heart.valid;
    }
    out->heart_valid = out->heart_valid && s->heart.valid;
    step_expire(&s->steps, now);
    out->steps = s->steps.count;
    out->cadence = out->motion_valid ? s->steps.cadence : 0.0f;
    out->pitch = s->orientation.pitch;
    out->roll = s->orientation.roll;
    out->acceleration = s->orientation.magnitude;
    out->dynamic_acceleration = s->features.vertical;
    out->gyro = s->orientation.gyro_magnitude;
    out->jerk = s->features.jerk;
    out->pressure = s->last_pressure;
    out->altitude_trend = s->altitude.trend;
    out->altitude = s->altitude.height;
    out->gps = *gps;
    out->sensor_status = (imu_fresh ? SENSOR_IMU : 0u) |
        (now - s->last_pressure_ms < BARO_STALE_MS && (s->pressure_count || s->altitude.valid) ? SENSOR_BARO : 0u) |
        (s->heart.initialized ? SENSOR_PPG : 0u) | (gps->time.valid ? SENSOR_GPS : 0u) |
        (display ? SENSOR_OLED : 0u) | (s->calibrated ? SENSOR_CALIBRATED : 0u);
    if (classify || !out->motion_valid) {
        if (classify) features_summarize(&s->features);
        const ActivityEvidence evidence = {
            .cadence = out->cadence, .variance = s->features.variance, .rms = s->features.rms,
            .gyro = s->orientation.gyro_magnitude, .pitch_range = s->features.pitch_range,
            .pitch = out->pitch, .forward_g = s->features.forward_mean,
            .height_change = s->altitude.delta, .height_per_step = s->altitude.per_step,
            .steps = s->altitude.steps, .motion_valid = out->motion_valid && s->features.valid,
            .trend_valid = out->altitude_valid && s->altitude.trend_valid
        };
        activity_update(&s->activity, &evidence, now);
        out->movement = s->activity.state;
        out->activity_valid = out->movement != MOVEMENT_UNKNOWN;
        out->direction = activity_direction(out->movement, &evidence,
                                            DIRECTION_CALIBRATED, DIRECTION_MOUNT_SIGN);
    }
    out->emergency = s->fall.state;
    out->fall_ms = s->fall.event_ms;
    out->fall_acknowledged = s->fall.acknowledged;
}
