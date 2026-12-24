#ifndef OWT_AHRS_MAHONY_H
#define OWT_AHRS_MAHONY_H

#include <stdint.h>
#include <stdbool.h>

typedef struct {
    float q0, q1, q2, q3;
    float ex_int, ey_int, ez_int;
    float kp, ki;

    float roll_deg;
    float pitch_deg;
    float yaw_deg;
    float tilt_deg;        /* Total angle from vertical (deg) */
    float accel_norm_g;    /* Latest |a| in g */
    float peak_impact_g;   /* Latched peak |a| in g */
    uint32_t sample_count;
} owt_ahrs_t;

void owt_ahrs_init(owt_ahrs_t *a);

/* Update with body-frame accel (m/s^2) and gyro (rad/s) */
void owt_ahrs_update(owt_ahrs_t *a,
                     float ax_mps2, float ay_mps2, float az_mps2,
                     float gx_rads, float gy_rads, float gz_rads,
                     float dt_s);

void owt_ahrs_reset_yaw(owt_ahrs_t *a);

#endif /* OWT_AHRS_MAHONY_H */
