#include "ahrs_mahony.h"
#include <math.h>
#include <string.h>

#define OWT_RAD_TO_DEG 57.295779513f
#define OWT_G_MPS2     9.80665f

void owt_ahrs_init(owt_ahrs_t *a) {
    memset(a, 0, sizeof(*a));
    a->q0 = 1.0f;
    a->kp = 1.2f;
    a->ki = 0.005f;
    a->accel_norm_g = 1.0f;
}

static float clampf(float v, float lo, float hi) {
    if (v < lo) return lo;
    if (v > hi) return hi;
    return v;
}

void owt_ahrs_update(owt_ahrs_t *a,
                     float ax_mps2, float ay_mps2, float az_mps2,
                     float gx_rads, float gy_rads, float gz_rads,
                     float dt_s) {
    if (!a || dt_s <= 0.0f || dt_s > 0.2f) return;
    if (!isfinite(ax_mps2) || !isfinite(ay_mps2) || !isfinite(az_mps2) ||
        !isfinite(gx_rads) || !isfinite(gy_rads) || !isfinite(gz_rads)) {
        return;
    }

    float norm_sq = ax_mps2 * ax_mps2 + ay_mps2 * ay_mps2 + az_mps2 * az_mps2;
    float norm_mps2 = sqrtf(norm_sq);
    a->accel_norm_g = norm_mps2 / OWT_G_MPS2;
    if (a->accel_norm_g > a->peak_impact_g) {
        a->peak_impact_g = a->accel_norm_g;
    }

    float q0 = a->q0, q1 = a->q1, q2 = a->q2, q3 = a->q3;

    /* Only fuse accelerometer when magnitude is reasonably near 1g (0.3g .. 2.5g) */
    if (a->accel_norm_g > 0.30f && a->accel_norm_g < 2.50f) {
        float inv_n = 1.0f / norm_mps2;
        float ax = ax_mps2 * inv_n;
        float ay = ay_mps2 * inv_n;
        float az = az_mps2 * inv_n;

        /* Estimated direction of gravity in body frame */
        float vx = 2.0f * (q1 * q3 - q0 * q2);
        float vy = 2.0f * (q0 * q1 + q2 * q3);
        float vz = q0 * q0 - q1 * q1 - q2 * q2 + q3 * q3;

        /* Error is cross product between measured and estimated gravity */
        float ex = (ay * vz - az * vy);
        float ey = (az * vx - ax * vz);
        float ez = (ax * vy - ay * vx);

        if (a->ki > 0.0f) {
            a->ex_int = clampf(a->ex_int + ex * a->ki * dt_s, -0.2f, 0.2f);
            a->ey_int = clampf(a->ey_int + ey * a->ki * dt_s, -0.2f, 0.2f);
            a->ez_int = clampf(a->ez_int + ez * a->ki * dt_s, -0.2f, 0.2f);
            gx_rads += a->ex_int;
            gy_rads += a->ey_int;
            gz_rads += a->ez_int;
        }
        gx_rads += a->kp * ex;
        gy_rads += a->kp * ey;
        gz_rads += a->kp * ez;
    }

    /* Integrate quaternion rate */
    float half_dt = 0.5f * dt_s;
    float dq0 = (-q1 * gx_rads - q2 * gy_rads - q3 * gz_rads) * half_dt;
    float dq1 = ( q0 * gx_rads + q2 * gz_rads - q3 * gy_rads) * half_dt;
    float dq2 = ( q0 * gy_rads - q1 * gz_rads + q3 * gx_rads) * half_dt;
    float dq3 = ( q0 * gz_rads + q1 * gy_rads - q2 * gx_rads) * half_dt;

    q0 += dq0; q1 += dq1; q2 += dq2; q3 += dq3;
    float qnorm = sqrtf(q0 * q0 + q1 * q1 + q2 * q2 + q3 * q3);
    if (!isfinite(qnorm) || qnorm < 1e-6f) {
        a->q0 = 1.0f; a->q1 = 0.0f; a->q2 = 0.0f; a->q3 = 0.0f;
    } else {
        float inv_q = 1.0f / qnorm;
        a->q0 = q0 * inv_q;
        a->q1 = q1 * inv_q;
        a->q2 = q2 * inv_q;
        a->q3 = q3 * inv_q;
    }

    /* Euler angles (ZYX aerospace convention) */
    float sinr_cosp = 2.0f * (a->q0 * a->q1 + a->q2 * a->q3);
    float cosr_cosp = 1.0f - 2.0f * (a->q1 * a->q1 + a->q2 * a->q2);
    a->roll_deg = atan2f(sinr_cosp, cosr_cosp) * OWT_RAD_TO_DEG;

    float sinp = clampf(2.0f * (a->q0 * a->q2 - a->q3 * a->q1), -1.0f, 1.0f);
    a->pitch_deg = asinf(sinp) * OWT_RAD_TO_DEG;

    float siny_cosp = 2.0f * (a->q0 * a->q3 + a->q1 * a->q2);
    float cosy_cosp = 1.0f - 2.0f * (a->q2 * a->q2 + a->q3 * a->q3);
    a->yaw_deg = atan2f(siny_cosp, cosy_cosp) * OWT_RAD_TO_DEG;

    /* Total tilt from vertical = acos(R33) */
    float r33 = clampf(1.0f - 2.0f * (a->q1 * a->q1 + a->q2 * a->q2), -1.0f, 1.0f);
    a->tilt_deg = acosf(r33) * OWT_RAD_TO_DEG;
    a->sample_count++;
}

void owt_ahrs_reset_yaw(owt_ahrs_t *a) {
    if (!a) return;
    float half_yaw = -0.5f * (a->yaw_deg / OWT_RAD_TO_DEG);
    float cz = cosf(half_yaw);
    float sz = sinf(half_yaw);
    float q0 = cz * a->q0 - sz * a->q3;
    float q1 = cz * a->q1 - sz * a->q2;
    float q2 = cz * a->q2 + sz * a->q1;
    float q3 = cz * a->q3 + sz * a->q0;
    a->q0 = q0; a->q1 = q1; a->q2 = q2; a->q3 = q3;
    a->yaw_deg = 0.0f;
}
