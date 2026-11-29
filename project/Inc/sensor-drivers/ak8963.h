#ifndef AK8963_H
#define AK8963_H

#include "sensor-drivers/mpu9250.h"

#ifdef __cplusplus
extern "C" {
#endif

/* Per-device state. Initialize after the MPU-9250 and reinitialize after any MPU reset. */
typedef struct {
    MPU9250_Handle_t *imu;
    Vec3f_t adjustment;
    uint8_t who_am_i;
    bool initialized;
} AK8963_Handle_t;

/* Uses the MPU-9250 auxiliary I2C master. Call from its foreground bus owner. */
Sensor_Status_t AK8963_Init(AK8963_Handle_t *dev, MPU9250_Handle_t *imu);
/* Call once per fresh MPU acquisition. Updates only the magnetic fields of imu->data, in native AK8963 axes and microtesla. */
Sensor_Status_t AK8963_ReadSample(AK8963_Handle_t *dev);

#ifdef __cplusplus
}
#endif

#endif /* AK8963_H */
