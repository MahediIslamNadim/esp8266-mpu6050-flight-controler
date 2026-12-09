#include "filter.h"
#include <math.h>

void pt1_init(pt1_t *f, float hz_cutoff, float dt) {
    f->alpha = dt / (dt + 1.0f / (2.0f * (float)M_PI * hz_cutoff));
    f->y = 0;
}

float pt1_update(pt1_t *f, float x) {
    f->y += f->alpha * (x - f->y);
    return f->y;
}

void mahony_init(mahony_t *m, float kp, float ki) {
    m->q0 = 1; m->q1 = m->q2 = m->q3 = 0;
    m->kp = kp; m->ki = ki;
    m->ix = m->iy = m->iz = 0;
}

// Standard Mahony IMU update (9th SO formulation, Mahony et al. 2008).
void mahony_update(mahony_t *m, float gx, float gy, float gz,
                   float ax, float ay, float az, float dt) {
    float q0 = m->q0, q1 = m->q1, q2 = m->q2, q3 = m->q3;
    float ex = 0, ey = 0, ez = 0;
    if (ax != 0 && ay != 0 && az != 0) {
        float recip = 1.0f / sqrtf(ax * ax + ay * ay + az * az);
        ax *= recip; ay *= recip; az *= recip;
        float vx = q1 * q3 - q0 * q2;          // estimated gravity direction
        float vy = q0 * q1 + q2 * q3;
        float vz = q0 * q0 - 0.5f + q3 * q3;
        ex += (ay * vz - az * vy);
        ey += (az * vx - ax * vz);
        ez += (ax * vy - ay * vx);
    }
    if (m->ki > 0) {
        m->ix += m->ki * ex * dt; m->iy += m->ki * ey * dt; m->iz += m->ki * ez * dt;
        gx += m->ix; gy += m->iy; gz += m->iz;
    }
    if (m->kp > 0) {
        gx += m->kp * ex; gy += m->kp * ey; gz += m->kp * ez;
    }
    gx *= 0.5f * dt; gy *= 0.5f * dt; gz *= 0.5f * dt;
    float qa = q0, qb = q1, qc = q2;
    q0 += (-qb * gx - qc * gy - q3 * gz);
    q1 += ( qa * gx + qc * gz - q3 * gy);
    q2 += ( qa * gy - qb * gz + q3 * gx);
    q3 += ( qa * gz + qb * gy - qc * gx);
    float n = 1.0f / sqrtf(q0*q0 + q1*q1 + q2*q2 + q3*q3);
    m->q0 = q0*n; m->q1 = q1*n; m->q2 = q2*n; m->q3 = q3*n;
}

void mahony_euler(const mahony_t *m, float *roll, float *pitch, float *yaw) {
    *roll  = atan2f(2*(m->q0*m->q1 + m->q2*m->q3), 1 - 2*(m->q1*m->q1 + m->q2*m->q2));
    *pitch = asinf(2*(m->q0*m->q2 - m->q3*m->q1));
    *yaw   = atan2f(2*(m->q0*m->q3 + m->q1*m->q2), 1 - 2*(m->q2*m->q2 + m->q3*m->q3));
}
