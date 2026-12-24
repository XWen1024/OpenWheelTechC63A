#ifndef OWT_KINEMATICS_H
#define OWT_KINEMATICS_H

#include <stdint.h>
#include <stdbool.h>
#include "param_store.h"

typedef struct {
    float cur_vx_mps;
    float cur_wz_radps;

    /* 64-bit cumulative encoder & odometry state */
    bool    enc_initialized;
    int32_t prev_raw_enc_l;
    int32_t prev_raw_enc_r;
    int64_t ticks_l;
    int64_t ticks_r;
    float   odom_x_m;
    float   odom_y_m;
    float   odom_yaw_rad;
    float   trip_distance_m;
} owt_kinematics_t;

typedef struct {
    int16_t motor_l_rpm;
    int16_t motor_r_rpm;
    float   ramped_vx_mps;
    float   ramped_wz_radps;
} owt_wheel_cmd_t;

typedef struct {
    float vx_mps;
    float wz_radps;
    float wheel_l_mps;
    float wheel_r_mps;
} owt_twist_fb_t;

void owt_kin_init(owt_kinematics_t *k);
void owt_kin_reset_ramp(owt_kinematics_t *k);
void owt_kin_reset_odom(owt_kinematics_t *k);

/* Inverse kinematics with ramp limiting, curvature-preserving wheel limit, trim & dir */
owt_wheel_cmd_t owt_kin_inverse(owt_kinematics_t *k, const owt_params_t *p,
                                float target_vx_mps, float target_wz_radps,
                                float dt_s, bool immediate_stop);

/* Forward kinematics from motor feedback in 0.1 RPM units */
owt_twist_fb_t owt_kin_forward(const owt_params_t *p,
                               int32_t act_motor_l_01rpm, int32_t act_motor_r_01rpm);

/* Update 64-bit ticks & differential odometry from 32-bit raw encoder counts */
void owt_kin_update_encoders(owt_kinematics_t *k, const owt_params_t *p,
                             int32_t raw_enc_l, int32_t raw_enc_r);

/* Fallback trapezoidal odometry integration from velocity when 0x6064 unsupported */
void owt_kin_integrate_velocity(owt_kinematics_t *k, float vx_mps, float wz_radps, float dt_s);

#endif /* OWT_KINEMATICS_H */
