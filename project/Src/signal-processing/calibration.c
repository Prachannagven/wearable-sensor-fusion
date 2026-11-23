#include "signal-processing/calibration.h"
#include <math.h>
#include <stddef.h>

void Calibration_MagAccumulate(MagCalibration_t *cal, const IMU_Data_t *sample) {
    if (cal == NULL || sample == NULL || !sample->mag_valid) return;
    Vec3f_t field = sample->mag_uT;
    if (!isfinite(field.x) || !isfinite(field.y) || !isfinite(field.z)) return;
    if (!cal->has_samples) {
        cal->minimum_uT = field;
        cal->maximum_uT = field;
        cal->has_samples = true;
        return;
    }
    cal->minimum_uT.x = fminf(cal->minimum_uT.x, field.x);
    cal->minimum_uT.y = fminf(cal->minimum_uT.y, field.y);
    cal->minimum_uT.z = fminf(cal->minimum_uT.z, field.z);
    cal->maximum_uT.x = fmaxf(cal->maximum_uT.x, field.x);
    cal->maximum_uT.y = fmaxf(cal->maximum_uT.y, field.y);
    cal->maximum_uT.z = fmaxf(cal->maximum_uT.z, field.z);
}

bool Calibration_MagGetBias(const MagCalibration_t *cal, Vec3f_t *bias_uT) {
    if (cal == NULL || bias_uT == NULL || !cal->has_samples) return false;
    bias_uT->x = 0.5f * (cal->minimum_uT.x + cal->maximum_uT.x);
    bias_uT->y = 0.5f * (cal->minimum_uT.y + cal->maximum_uT.y);
    bias_uT->z = 0.5f * (cal->minimum_uT.z + cal->maximum_uT.z);
    return true;
}
