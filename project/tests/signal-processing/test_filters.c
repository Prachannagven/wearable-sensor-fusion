#include "signal-processing/imu_filter.h"
#include "signal-processing/ppg_filter.h"

#include <assert.h>
#include <math.h>
#include <stdio.h>

static void test_imu(void) {
    ImuFilter_t filter;
    ImuFilterOutput_t output = {0};
    IMU_Data_t sample = {
        .timestamp_ms = UINT32_MAX - 30U,
        .accel_g = {0.0f, 0.0f, 1.0f},
        .gyro_dps = {1.5f, -0.8f, 0.3f},
        .valid = true
    };
    ImuFilter_Init(&filter);
    for (unsigned i = 0; i < IMU_CAL_SAMPLES; ++i) {
        assert(!ImuFilter_Update(&filter, &sample, &output));
        sample.timestamp_ms += 10U;
    }
    assert(filter.calibrated);
    assert(ImuFilter_Update(&filter, &sample, &output));
    assert(fabsf(output.gyro_dps.x) < 0.001f);
    assert(output.orientation.valid && output.orientation.timestamp_ms == sample.timestamp_ms);
    assert(output.orientation.quaternion_valid);
    assert(fabsf(output.orientation.attitude.w * output.orientation.attitude.w +
                 output.orientation.attitude.x * output.orientation.attitude.x +
                 output.orientation.attitude.y * output.orientation.attitude.y +
                 output.orientation.attitude.z * output.orientation.attitude.z - 1.0f) < 0.001f);
    assert(output.tilt_from_rest_deg < 0.1f);
    assert(output.impact_magnitude_rate_g_s == 0.0f);

    sample.accel_g.z = 4.0f;
    assert(!ImuFilter_Update(&filter, &sample, &output));
    sample.timestamp_ms += 12U;
    assert(ImuFilter_Update(&filter, &sample, &output));
    assert(fabsf(output.accel_magnitude_g - 2.5f) < 0.001f);
    assert(fabsf(output.impact_magnitude_g - 2.8f) < 0.001f);
    assert(fabsf(output.impact_magnitude_rate_g_s - 250.0f) < 0.01f);

    sample.timestamp_ms += 100U;
    sample.valid = false;
    assert(!ImuFilter_Update(&filter, &sample, &output));
    sample.valid = true;
    assert(ImuFilter_Update(&filter, &sample, &output));
    assert(output.impact_magnitude_rate_g_s == 0.0f);
}

static void test_ppg(void) {
    PpgFilter_t filter;
    PPG_Data_t sample = {.valid = true, .ir = 80000U};
    PpgFilter_Init(&filter, 100.0f);
    assert(!PpgFilter_Update(&filter, &sample, true).good);

    unsigned beats = 0U;
    float previous = 0.0f;
    PpgFilterOutput_t output;
    for (unsigned i = 0; i < 2000; ++i) {
        const float time_s = (float)i * 0.01f;
        sample.ir = (uint32_t)(80000.0f - 400.0f * sinf(6.2831853f * 1.2f * time_s));
        sample.timestamp_ms = i * 10U;
        output = PpgFilter_Update(&filter, &sample, true);
        if (i >= 500U && previous < 0.0f && output.pulse_ac >= 0.0f) ++beats;
        previous = output.pulse_ac;
    }
    assert(beats == 18U);
    assert(output.good && output.timestamp_ms == sample.timestamp_ms);
    assert(!PpgFilter_Update(&filter, &sample, false).good);
    sample.valid = false;
    assert(!PpgFilter_Update(&filter, &sample, true).good);
}

static void test_bpm(void) {
    BpmFilter_t filter;
    float bpm;
    BpmFilter_Init(&filter);
    assert(BpmFilter_Update(&filter, 72.0f, true, &bpm));
    assert(bpm == 72.0f);
    assert(!BpmFilter_Update(&filter, 140.0f, true, &bpm));
    assert(!BpmFilter_Update(&filter, 140.0f, false, &bpm));
    assert(filter.rejects == 0U && bpm == 72.0f);
    assert(!BpmFilter_Update(&filter, NAN, true, &bpm));
    assert(BpmFilter_Update(&filter, 73.0f, true, &bpm));
    assert(fabsf(bpm - 72.25f) < 0.01f);
}

int main(void) {
    test_imu();
    test_ppg();
    test_bpm();
    puts("Filter tests passed.");
    return 0;
}
