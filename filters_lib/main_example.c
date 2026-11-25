/* main_example.c - how the pieces fit together (no HAL). */
#include "stm32f4xx.h"
#include "i2c_f4.h"
#include "mpu6050.h"
#include "imu_filter.h"
#include "ppg_filter.h"

#define CPU_HZ 16000000UL     /* must match your real core clock (16 MHz = default HSI) */

int main(void)
{
    static ImuFilter imu;  static ImuOut out;  ImuSample s;

    Tick_Init(CPU_HZ);
    I2C1_Init();
    if (MPU6050_Init() != 0) { while (1) { } }       /* sensor not found: check wiring/address */

    ImuFilter_Init(&imu);
    ImuFilter_StartCalibration(&imu);                /* keep the device still ~5 s */

    while (1) {
        if (imu_tick) {                              /* every 10 ms */
            imu_tick = 0;
            if (MPU6050_Read(&s) == 0) {
                if (!imu.calibrated) ImuFilter_CalibrateStep(&imu, &s);
                else {
                    ImuFilter_Process(&imu, &s, &out);
                    /* steps / cadence / activity -> out.a_mag, out.ax..out.gz
                     * fall detection             -> out.a_mag_fall, out.jerk_fall, out.tilt */
                }
            }
        }
    }
}
