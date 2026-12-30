#include "attitude.h"

#include <math.h>

#define RAD_TO_DEG_F 57.2957795f

void mahony_init(mahony_t *m, float kp, float ki) {
    if (!m) return;
    m->kp = isfinite(kp) ? kp : 0.0f;
    m->ki = isfinite(ki) ? ki : 0.0f;
    mahony_reset(m);
}

void mahony_reset(mahony_t *m) {
    if (!m) return;
    m->q0 = 1.0f;
    m->q1 = 0.0f;
    m->q2 = 0.0f;
    m->q3 = 0.0f;
    m->ix = 0.0f;
    m->iy = 0.0f;
    m->iz = 0.0f;
}

void mahony_align_accel(mahony_t *m, float ax, float ay, float az) {
    if (!m) return;
    mahony_reset(m);
    if (!isfinite(ax) || !isfinite(ay) || !isfinite(az)) return;
    float norm_sq = ax * ax + ay * ay + az * az;
    if (!isfinite(norm_sq) || norm_sq < 1e-6f) return;

    float inv = 1.0f / sqrtf(norm_sq);
    ax *= inv;
    ay *= inv;
    az *= inv;

    float roll  = atan2f(ay, az);
    float pitch = atan2f(-ax, sqrtf(ay * ay + az * az));

    float cr = cosf(0.5f * roll);
    float sr = sinf(0.5f * roll);
    float cp = cosf(0.5f * pitch);
    float sp = sinf(0.5f * pitch);

    m->q0 =  cp * cr;
    m->q1 =  cp * sr;
    m->q2 =  sp * cr;
    m->q3 = -sp * sr;
}

void mahony_update(mahony_t *m,
                   float gx, float gy, float gz,
                   float ax, float ay, float az,
                   float dt, bool accel_in_g) {
    if (!m || !isfinite(dt) || dt <= 0.0f) return;
    if (!isfinite(gx) || !isfinite(gy) || !isfinite(gz)) return;

    float q0 = m->q0, q1 = m->q1, q2 = m->q2, q3 = m->q3;
    float ex = 0.0f, ey = 0.0f, ez = 0.0f;

    bool accel_finite = isfinite(ax) && isfinite(ay) && isfinite(az);
    float norm_sq = accel_finite ? (ax * ax + ay * ay + az * az) : 0.0f;
    bool accel_valid = accel_finite && isfinite(norm_sq) && (norm_sq > 1e-6f);
    if (accel_valid && accel_in_g) {
        // Gate out free-fall (<0.4g) and hard vibration/punch-out (>1.8g)
        accel_valid = (norm_sq > (0.4f * 0.4f)) && (norm_sq < (1.8f * 1.8f));
    }

    if (accel_valid) {
        float recip = 1.0f / sqrtf(norm_sq);
        ax *= recip;
        ay *= recip;
        az *= recip;

        // Estimated unit upward normal (+Z world) expressed in body frame
        float vx = 2.0f * (q1 * q3 - q0 * q2);
        float vy = 2.0f * (q0 * q1 + q2 * q3);
        float vz = q0 * q0 - q1 * q1 - q2 * q2 + q3 * q3;

        // Error = measured_up x estimated_up
        ex = (ay * vz - az * vy);
        ey = (az * vx - ax * vz);
        ez = (ax * vy - ay * vx);

        if (m->ki > 0.0f) {
            m->ix += m->ki * ex * dt;
            m->iy += m->ki * ey * dt;
            m->iz += m->ki * ez * dt;
            // Clamp integral bias correction to +/-0.2 rad/s (~11.5 dps)
            const float i_lim = 0.20f;
            if (m->ix >  i_lim) m->ix =  i_lim;
            if (m->ix < -i_lim) m->ix = -i_lim;
            if (m->iy >  i_lim) m->iy =  i_lim;
            if (m->iy < -i_lim) m->iy = -i_lim;
            if (m->iz >  i_lim) m->iz =  i_lim;
            if (m->iz < -i_lim) m->iz = -i_lim;
        } else {
            m->ix = m->iy = m->iz = 0.0f;
        }

        gx += m->kp * ex + m->ix;
        gy += m->kp * ey + m->iy;
        gz += m->kp * ez + m->iz;
    }

    // Integrate quaternion rate: q_dot = 0.5 * q (*) [0, gx, gy, gz]
    float half_dt = 0.5f * dt;
    gx *= half_dt;
    gy *= half_dt;
    gz *= half_dt;

    float qa = q0, qb = q1, qc = q2;
    q0 += (-qb * gx - qc * gy - q3 * gz);
    q1 += ( qa * gx + qc * gz - q3 * gy);
    q2 += ( qa * gy - qb * gz + q3 * gx);
    q3 += ( qa * gz + qb * gy - qc * gx);

    float q_norm = sqrtf(q0 * q0 + q1 * q1 + q2 * q2 + q3 * q3);
    if (isfinite(q_norm) && q_norm > 1e-9f) {
        float inv = 1.0f / q_norm;
        m->q0 = q0 * inv;
        m->q1 = q1 * inv;
        m->q2 = q2 * inv;
        m->q3 = q3 * inv;
    } else {
        mahony_reset(m);
    }
}

void mahony_euler(const mahony_t *m, float *roll_rad, float *pitch_rad, float *yaw_rad) {
    if (!m) return;
    float sinp = 2.0f * (m->q0 * m->q2 - m->q3 * m->q1);
    if (sinp >= 1.0f) sinp = 1.0f;
    if (sinp <= -1.0f) sinp = -1.0f;

    if (roll_rad) {
        *roll_rad = atan2f(2.0f * (m->q0 * m->q1 + m->q2 * m->q3),
                           1.0f - 2.0f * (m->q1 * m->q1 + m->q2 * m->q2));
    }
    if (pitch_rad) {
        *pitch_rad = asinf(sinp);
    }
    if (yaw_rad) {
        *yaw_rad = atan2f(2.0f * (m->q0 * m->q3 + m->q1 * m->q2),
                         1.0f - 2.0f * (m->q2 * m->q2 + m->q3 * m->q3));
    }
}

void mahony_get_attitude(const mahony_t *m, attitude_t *out) {
    if (!m || !out) return;
    mahony_euler(m, &out->roll_rad, &out->pitch_rad, &out->yaw_rad);
    out->roll_deg  = out->roll_rad  * RAD_TO_DEG_F;
    out->pitch_deg = out->pitch_rad * RAD_TO_DEG_F;
    out->yaw_deg   = out->yaw_rad   * RAD_TO_DEG_F;
}

bool attitude_is_level(const attitude_t *att, float max_tilt_deg) {
    if (!att || !isfinite(att->roll_deg) || !isfinite(att->pitch_deg) || !isfinite(max_tilt_deg)) {
        return false;
    }
    return fabsf(att->roll_deg) <= max_tilt_deg &&
           fabsf(att->pitch_deg) <= max_tilt_deg;
}
