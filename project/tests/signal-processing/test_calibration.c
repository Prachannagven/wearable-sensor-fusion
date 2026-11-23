#include "signal-processing/calibration.h"
#include <assert.h>

int main(void) {
    MagCalibration_t cal = {0};
    Vec3f_t bias;
    IMU_Data_t sample = {0};
    assert(!Calibration_MagGetBias(&cal, &bias));
    Calibration_MagAccumulate(&cal, &sample);
    assert(!Calibration_MagGetBias(&cal, &bias));

    sample.mag_valid = true;
    sample.mag_uT = (Vec3f_t){-10.0f, 20.0f, -30.0f};
    Calibration_MagAccumulate(&cal, &sample);
    sample.mag_uT = (Vec3f_t){30.0f, -10.0f, 10.0f};
    Calibration_MagAccumulate(&cal, &sample);

    sample.mag_valid = false;
    sample.mag_uT = (Vec3f_t){1000.0f, 1000.0f, 1000.0f};
    Calibration_MagAccumulate(&cal, &sample);
    assert(Calibration_MagGetBias(&cal, &bias));
    assert(bias.x == 10.0f && bias.y == 5.0f && bias.z == -10.0f);
    return 0;
}
