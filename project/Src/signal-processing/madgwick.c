#include "signal-processing/madgwick.h"
#include "thresholds.h"
#include <math.h>
#include <stddef.h>
static bool normalize4(float *a, float *b, float *c, float *d)
{
    const float norm = sqrtf((*a) * (*a) + (*b) * (*b) + (*c) * (*c) + (*d) * (*d));
    if (!isfinite(norm) || norm <= 1.0e-6f) return false;
    *a /= norm; *b /= norm; *c /= norm; *d /= norm;
    return true;
}

void Madgwick_Init(MadgwickFilter *f, float beta, float ax, float ay, float az)
{
    if (f == NULL) return;
    const float norm = sqrtf(ax * ax + ay * ay + az * az);
    if (!isfinite(norm) || norm <= 1.0e-6f) {
        f->beta = beta;
        f->q0 = 1.0f; f->q1 = 0.0f; f->q2 = 0.0f; f->q3 = 0.0f;
        return;
    }

    ax /= norm; ay /= norm; az /= norm;
    /* Zero-yaw roll/pitch initialization via the half-angle identities. */
    const float horizontal = sqrtf(ay*ay + az*az);
    const float cos_roll = horizontal > 1.0e-6f
                           ? fmaxf(-1.0f, fminf(1.0f, az/horizontal)) : 1.0f;
    const float cr = sqrtf(0.5f * (1.0f + cos_roll));
    float sr = sqrtf(0.5f * (1.0f - cos_roll));
    if (ay < 0.0f) sr = -sr;
    const float cos_pitch = fminf(1.0f, horizontal);
    const float cp = sqrtf(0.5f * (1.0f + cos_pitch));
    float sp = sqrtf(0.5f * (1.0f - cos_pitch));
    if (ax > 0.0f) sp = -sp;
    f->beta = beta;
    f->q0 = cr * cp;
    f->q1 = sr * cp;
    f->q2 = cr * sp;
    f->q3 = -sr * sp;
    (void)normalize4(&f->q0, &f->q1, &f->q2, &f->q3);
}

bool Madgwick_Update(MadgwickFilter *f, Vec3f_t gyro, Vec3f_t accel,
                     const Vec3f_t *mag, float dt, bool *mag_used) {
    if (mag_used != NULL) *mag_used = false;
    if (f == NULL || !isfinite(dt) || dt <= 0.0f || dt > IMU_MAX_GAP_MS * 0.001f ||
        !isfinite(f->beta) || f->beta < 0.0f ||
        !isfinite(gyro.x) || !isfinite(gyro.y) || !isfinite(gyro.z) ||
        !isfinite(accel.x) || !isfinite(accel.y) || !isfinite(accel.z)) return false;

    const float w = f->q0, x = f->q1, y = f->q2, z = f->q3;
    float dw = 0.5f * (-x*gyro.x - y*gyro.y - z*gyro.z);
    float dx = 0.5f * ( w*gyro.x + y*gyro.z - z*gyro.y);
    float dy = 0.5f * ( w*gyro.y - x*gyro.z + z*gyro.x);
    float dz = 0.5f * ( w*gyro.z + x*gyro.y - y*gyro.x);
    const float norm = sqrtf(accel.x*accel.x + accel.y*accel.y + accel.z*accel.z);
    bool corrected = false;
    if (norm > 1.0e-6f && isfinite(norm)) {
        const float a = 2*(x*z - w*y) - accel.x/norm;
        const float b = 2*(w*x + y*z) - accel.y/norm;
        const float c = 1 - 2*(x*x + y*y) - accel.z/norm;
        float sw = -2*y*a + 2*x*b;
        float sx = 2*z*a + 2*w*b - 4*x*c;
        float sy = -2*w*a + 2*z*b - 4*y*c;
        float sz = 2*x*a + 2*y*b;
        if (mag != NULL) {
            const float m = sqrtf(mag->x*mag->x + mag->y*mag->y + mag->z*mag->z);
            if (m >= MAG_MIN_UT && m <= MAG_MAX_UT) {
                const float mx = mag->x/m, my = mag->y/m, mz = mag->z/m;
                /* Rotate the field into the reference frame and project it onto XZ.
                 * Treat this reference field as constant when taking the Jacobian. */
                const float hx = (1-2*(y*y+z*z))*mx + 2*(x*y-w*z)*my + 2*(x*z+w*y)*mz;
                const float hy = 2*(x*y+w*z)*mx + (1-2*(x*x+z*z))*my + 2*(y*z-w*x)*mz;
                const float bz = 2*(x*z-w*y)*mx + 2*(y*z+w*x)*my + (1-2*(x*x+y*y))*mz;
                const float bx = sqrtf(hx*hx + hy*hy);
                if (bx >= MAG_HORIZONTAL_MIN) {
                    const float u = bx*(1-2*(y*y+z*z)) + 2*bz*(x*z-w*y) - mx;
                    const float v = 2*bx*(x*y-w*z) + 2*bz*(w*x+y*z) - my;
                    const float r = 2*bx*(x*z+w*y) + bz*(1-2*(x*x+y*y)) - mz;
                    sw += -2*bz*y*u + 2*(-bx*z+bz*x)*v + 2*bx*y*r;
                    sx += 2*bz*z*u + 2*(bx*y+bz*w)*v + 2*(bx*z-2*bz*x)*r;
                    sy += 2*(-2*bx*y-bz*w)*u + 2*(bx*x+bz*z)*v + 2*(bx*w-2*bz*y)*r;
                    sz += 2*(-2*bx*z+bz*x)*u + 2*(-bx*w+bz*y)*v + 2*bx*x*r;
                    corrected = true;
                }
            }
        }
        if (normalize4(&sw, &sx, &sy, &sz)) {
            dw -= f->beta*sw;
            dx -= f->beta*sx;
            dy -= f->beta*sy;
            dz -= f->beta*sz;
        }
    }
    float qw = w + dw*dt, qx = x + dx*dt, qy = y + dy*dt, qz = z + dz*dt;
    if (!normalize4(&qw, &qx, &qy, &qz)) return false;
    f->q0 = qw; f->q1 = qx; f->q2 = qy; f->q3 = qz;
    if (mag_used != NULL) *mag_used = corrected;
    return true;
}

bool Madgwick_UpdateIMU(MadgwickFilter *f, float gx, float gy, float gz,
                        float ax, float ay, float az, float dt) {
    return Madgwick_Update(f, (Vec3f_t){gx, gy, gz}, (Vec3f_t){ax, ay, az}, NULL, dt, NULL);
}
