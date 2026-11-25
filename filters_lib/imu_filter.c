#include "imu_filter.h"
#include <math.h>

#define RAD2DEG 57.2957795f
#define DEG2RAD 0.01745329252f

static float roll_from_acc(float ax, float ay, float az)  { (void)ax; return atan2f(ay, az) * RAD2DEG; }
static float pitch_from_acc(float ax, float ay, float az) { return atan2f(-ax, sqrtf(ay * ay + az * az)) * RAD2DEG; }

void ImuFilter_Init(ImuFilter *f)
{
    for (int i = 0; i < 6; i++) { Median3_Init(&f->med[i]); MovAvg_Init(&f->ma[i], IMU_MA_LEN); }
    for (int i = 0; i < 3; i++) Ema_Init(&f->fall_ema[i], 0.6f);   /* light smoothing only */
    Comp_Init(&f->c_roll, 0.98f, 0.0f);
    Comp_Init(&f->c_pitch, 0.98f, 0.0f);
    f->calibrated = 0; f->have_prev = 0; f->prev_fall_mag = 1.0f;
    f->cal_count = 0;
}

void ImuFilter_StartCalibration(ImuFilter *f)
{
    f->cal_count = 0;
    for (int i = 0; i < 6; i++) f->cal_sum[i] = 0.0;
    f->calibrated = 0;
}

uint8_t ImuFilter_CalibrateStep(ImuFilter *f, const ImuSample *s)
{
    f->cal_sum[0] += s->ax; f->cal_sum[1] += s->ay; f->cal_sum[2] += s->az;
    f->cal_sum[3] += s->gx; f->cal_sum[4] += s->gy; f->cal_sum[5] += s->gz;
    if (++f->cal_count < IMU_CAL_SAMPLES) return 0;

    float n = (float)IMU_CAL_SAMPLES;
    float ax = (float)(f->cal_sum[0] / n), ay = (float)(f->cal_sum[1] / n), az = (float)(f->cal_sum[2] / n);
    f->gyro_off[0] = (float)(f->cal_sum[3] / n);
    f->gyro_off[1] = (float)(f->cal_sum[4] / n);
    f->gyro_off[2] = (float)(f->cal_sum[5] / n);

    float m = sqrtf(ax * ax + ay * ay + az * az);
    f->ref_g[0] = ax / m; f->ref_g[1] = ay / m; f->ref_g[2] = az / m;

    /* restart filters and seed the angles from the resting orientation */
    ImuFilter_Init(f);
    f->gyro_off[0] = (float)(f->cal_sum[3] / n);
    f->gyro_off[1] = (float)(f->cal_sum[4] / n);
    f->gyro_off[2] = (float)(f->cal_sum[5] / n);
    f->ref_g[0] = ax / m; f->ref_g[1] = ay / m; f->ref_g[2] = az / m;
    f->c_roll.angle  = roll_from_acc(ax, ay, az);
    f->c_pitch.angle = pitch_from_acc(ax, ay, az);
    f->calibrated = 1;
    return 1;
}

void ImuFilter_Process(ImuFilter *f, const ImuSample *s, ImuOut *o)
{
    const float dt = 1.0f / IMU_FS_HZ;

    /* 1) remove gyro bias */
    float in[6] = { s->ax, s->ay, s->az,
                    s->gx - f->gyro_off[0], s->gy - f->gyro_off[1], s->gz - f->gyro_off[2] };

    /* 2) smoothed path: median3 (kills spikes) -> moving average of 5 */
    float sm[6];
    for (int i = 0; i < 6; i++) sm[i] = MovAvg_Update(&f->ma[i], Median3_Update(&f->med[i], in[i]));
    o->ax = sm[0]; o->ay = sm[1]; o->az = sm[2];
    o->gx = sm[3]; o->gy = sm[4]; o->gz = sm[5];
    o->a_mag = sqrtf(sm[0] * sm[0] + sm[1] * sm[1] + sm[2] * sm[2]);

    /* 3) fall path: very light filter so impacts are NOT flattened */
    float fx = Ema_Update(&f->fall_ema[0], in[0]);
    float fy = Ema_Update(&f->fall_ema[1], in[1]);
    float fz = Ema_Update(&f->fall_ema[2], in[2]);
    o->a_mag_fall = sqrtf(fx * fx + fy * fy + fz * fz);
    o->jerk_fall  = f->have_prev ? (o->a_mag_fall - f->prev_fall_mag) / dt : 0.0f;
    f->prev_fall_mag = o->a_mag_fall; f->have_prev = 1;

    /* 4) tilt: complementary filter (gyro for short term, accel to cancel drift) */
    o->roll  = Comp_Update(&f->c_roll,  sm[3], roll_from_acc(sm[0], sm[1], sm[2]),  dt);
    o->pitch = Comp_Update(&f->c_pitch, sm[4], pitch_from_acc(sm[0], sm[1], sm[2]), dt);

    float r = o->roll * DEG2RAD, p = o->pitch * DEG2RAD;
    float g[3] = { -sinf(p), sinf(r) * cosf(p), cosf(r) * cosf(p) };   /* gravity dir */
    float dot = g[0] * f->ref_g[0] + g[1] * f->ref_g[1] + g[2] * f->ref_g[2];
    if (dot > 1.0f) dot = 1.0f; else if (dot < -1.0f) dot = -1.0f;
    o->tilt = acosf(dot) * RAD2DEG;
}
