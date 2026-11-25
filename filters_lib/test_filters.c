/* Host-side check: gcc -O2 test_filters.c filters.c imu_filter.c ppg_filter.c -lm -o test */
#include <stdio.h>
#include <stdlib.h>
#include <math.h>
#include "imu_filter.h"
#include "ppg_filter.h"

static float rnd(void) { return (float)rand() / RAND_MAX * 2.0f - 1.0f; }

int main(void)
{
    srand(1);
    ImuFilter f; ImuOut o; ImuSample s;
    ImuFilter_Init(&f); ImuFilter_StartCalibration(&f);

    /* still: gravity on z, gyro bias (1.5, -0.8, 0.3), noise */
    for (int i = 0; i < IMU_CAL_SAMPLES; i++) {
        s = (ImuSample){ 0.02f*rnd(), 0.02f*rnd(), 1.0f+0.02f*rnd(), 1.5f+0.3f*rnd(), -0.8f+0.3f*rnd(), 0.3f+0.3f*rnd() };
        ImuFilter_CalibrateStep(&f, &s);
    }
    printf("gyro offsets: %.2f %.2f %.2f (expect 1.5 -0.8 0.3)\n", f.gyro_off[0], f.gyro_off[1], f.gyro_off[2]);

    /* walking-like 2 Hz signal on az + noise + occasional spikes */
    double e_raw = 0, e_f = 0; int N = 1000;
    for (int i = 0; i < N; i++) {
        float t = i / 100.0f, clean = 1.0f + 0.4f * sinf(6.2831853f * 2.0f * t);
        float noisy = clean + 0.15f * rnd() + ((i % 97 == 0) ? 1.5f : 0.0f);
        s = (ImuSample){ 0, 0, noisy, 1.5f, -0.8f, 0.3f };
        ImuFilter_Process(&f, &s, &o);
        if (i > 50) { e_raw += (noisy - clean) * (noisy - clean); e_f += (o.az - clean) * (o.az - clean); }
    }
    printf("az RMS error: raw %.3f g -> filtered %.3f g\n", sqrt(e_raw/(N-50)), sqrt(e_f/(N-50)));

    /* tilt: rotate device 90 deg about x (gravity moves from z to y) */
    for (int i = 0; i < 300; i++) { s = (ImuSample){ 0, 1.0f, 0, 1.5f, -0.8f, 0.3f }; ImuFilter_Process(&f, &s, &o); }
    printf("tilt after 90 deg rotation: %.1f deg\n", o.tilt);

    /* fall impact must survive on the fall path */
    ImuFilter_Process(&f, &(ImuSample){0,1.0f,0,1.5f,-0.8f,0.3f}, &o);
    ImuFilter_Process(&f, &(ImuSample){0,4.0f,0,1.5f,-0.8f,0.3f}, &o);
    printf("impact 4.0 g -> fall path %.2f g, smoothed path %.2f g\n", o.a_mag_fall, o.a_mag);

    /* PPG: 72 BPM (1.2 Hz) on DC 80000, noisy */
    PpgFilter p; PpgFilter_Init(&p); uint8_t good = 0; float prev = 0; int beats = 0;
    for (int i = 0; i < 2000; i++) {
        float t = i / 100.0f;
        uint32_t ir = (uint32_t)(80000 - 400 * sinf(6.2831853f * 1.2f * t) + 150 * rnd());
        float ac = PpgFilter_Update(&p, ir, &good);
        if (i > 500 && prev < 0 && ac >= 0) beats++;
        prev = ac;
    }
    printf("PPG: good=%u, beats in 15 s = %d (expect ~18 -> 72 BPM)\n", good, beats);

    BpmFilter b; BpmFilter_Init(&b);
    float in[] = { 72, 73, 71, 140, 72, 74, 73 }; float outb = 0;
    for (int i = 0; i < 7; i++) outb = BpmFilter_Update(&b, in[i], 1);
    printf("BPM with a 140 glitch -> %.0f\n", outb);
    return 0;
}
