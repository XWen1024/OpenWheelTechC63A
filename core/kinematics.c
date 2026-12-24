#include "kinematics.h"
#include <math.h>
#include <string.h>

#define OWT_PI 3.14159265358979323846f

static float clampf(float v, float lo, float hi) {
    if (v < lo) return lo;
    if (v > hi) return hi;
    return v;
}

static float ramp_toward(float cur, float target, float accel_rate, float decel_rate, float dt_s) {
    float diff = target - cur;
    /* Deceleration when moving toward zero or reversing sign */
    bool decel = (fabsf(target) < fabsf(cur)) || ((cur * target) < 0.0f);
    float max_step = (decel ? decel_rate : accel_rate) * dt_s;
    if (max_step < 0.0f) max_step = 0.0f;
    if (diff > max_step) return cur + max_step;
    if (diff < -max_step) return cur - max_step;
    return target;
}

void owt_kin_init(owt_kinematics_t *k) {
    memset(k, 0, sizeof(*k));
}

void owt_kin_reset_ramp(owt_kinematics_t *k) {
    k->cur_vx_mps = 0.0f;
    k->cur_wz_radps = 0.0f;
}

void owt_kin_reset_odom(owt_kinematics_t *k) {
    k->enc_initialized = false;
    k->ticks_l = 0;
    k->ticks_r = 0;
    k->odom_x_m = 0.0f;
    k->odom_y_m = 0.0f;
    k->odom_yaw_rad = 0.0f;
    k->trip_distance_m = 0.0f;
}

owt_wheel_cmd_t owt_kin_inverse(owt_kinematics_t *k, const owt_params_t *p,
                                float target_vx_mps, float target_wz_radps,
                                float dt_s, bool immediate_stop) {
    owt_wheel_cmd_t out = {0};
    if (!k || !p || p->wheel_diameter_m <= 0.01f || p->wheel_track_m <= 0.01f) {
        return out;
    }

    if (immediate_stop || !isfinite(target_vx_mps) || !isfinite(target_wz_radps)) {
        k->cur_vx_mps = 0.0f;
        k->cur_wz_radps = 0.0f;
        return out;
    }

    float tvx = clampf(target_vx_mps, -p->max_vx_mps, p->max_vx_mps);
    float twz = clampf(target_wz_radps, -p->max_wz_radps, p->max_wz_radps);

    if (dt_s > 0.0f && dt_s < 0.5f) {
        k->cur_vx_mps   = ramp_toward(k->cur_vx_mps, tvx, p->accel_vx_mps2, p->decel_vx_mps2, dt_s);
        k->cur_wz_radps = ramp_toward(k->cur_wz_radps, twz, p->accel_wz_radps2, p->accel_wz_radps2 * 1.5f, dt_s);
    } else {
        k->cur_vx_mps   = tvx;
        k->cur_wz_radps = twz;
    }

    /* Snap micro residuals to exact 0 */
    if (fabsf(tvx) < 1e-4f && fabsf(k->cur_vx_mps) < 1e-3f) k->cur_vx_mps = 0.0f;
    if (fabsf(twz) < 1e-4f && fabsf(k->cur_wz_radps) < 1e-3f) k->cur_wz_radps = 0.0f;

    float half_b = 0.5f * p->wheel_track_m;
    float v_l = k->cur_vx_mps - k->cur_wz_radps * half_b;
    float v_r = k->cur_vx_mps + k->cur_wz_radps * half_b;

    float circ = OWT_PI * p->wheel_diameter_m;
    float v_wheel_max = ((float)p->max_rpm) * circ / 60.0f;
    float peak = fmaxf(fabsf(v_l), fabsf(v_r));
    if (peak > v_wheel_max && peak > 1e-6f) {
        float scale = v_wheel_max / peak;
        v_l *= scale;
        v_r *= scale;
    }

    float rpm_l_f = (v_l * p->left_trim * 60.0f) / circ;
    float rpm_r_f = (v_r * p->right_trim * 60.0f) / circ;

    float max_rpm_f = (float)p->max_rpm;
    rpm_l_f = clampf(rpm_l_f, -max_rpm_f, max_rpm_f);
    rpm_r_f = clampf(rpm_r_f, -max_rpm_f, max_rpm_f);

    int16_t phys_l = (int16_t)lroundf(rpm_l_f * (float)p->left_dir);
    int16_t phys_r = (int16_t)lroundf(rpm_r_f * (float)p->right_dir);

    if (p->swap_lr) {
        out.motor_l_rpm = phys_r;
        out.motor_r_rpm = phys_l;
    } else {
        out.motor_l_rpm = phys_l;
        out.motor_r_rpm = phys_r;
    }
    out.ramped_vx_mps = k->cur_vx_mps;
    out.ramped_wz_radps = k->cur_wz_radps;
    return out;
}

owt_twist_fb_t owt_kin_forward(const owt_params_t *p,
                               int32_t act_motor_l_01rpm, int32_t act_motor_r_01rpm) {
    owt_twist_fb_t fb = {0};
    if (!p || p->wheel_diameter_m <= 0.01f || p->wheel_track_m <= 0.01f) {
        return fb;
    }

    int32_t m_l = p->swap_lr ? act_motor_r_01rpm : act_motor_l_01rpm;
    int32_t m_r = p->swap_lr ? act_motor_l_01rpm : act_motor_r_01rpm;

    float rpm_l = ((float)m_l * 0.1f) * (float)p->left_dir;
    float rpm_r = ((float)m_r * 0.1f) * (float)p->right_dir;

    float circ = OWT_PI * p->wheel_diameter_m;
    float v_l = (rpm_l / 60.0f) * circ / p->left_trim;
    float v_r = (rpm_r / 60.0f) * circ / p->right_trim;

    fb.wheel_l_mps = v_l;
    fb.wheel_r_mps = v_r;
    fb.vx_mps      = 0.5f * (v_l + v_r);
    fb.wz_radps    = (v_r - v_l) / p->wheel_track_m;
    return fb;
}

static float wrap_pi(float a) {
    while (a > OWT_PI)  a -= 2.0f * OWT_PI;
    while (a < -OWT_PI) a += 2.0f * OWT_PI;
    return a;
}

void owt_kin_update_encoders(owt_kinematics_t *k, const owt_params_t *p,
                             int32_t raw_enc_l, int32_t raw_enc_r) {
    if (!k || !p || p->encoder_cpr == 0U || p->wheel_track_m <= 0.01f) return;

    int32_t m_l = p->swap_lr ? raw_enc_r : raw_enc_l;
    int32_t m_r = p->swap_lr ? raw_enc_l : raw_enc_r;

    if (!k->enc_initialized) {
        k->prev_raw_enc_l = m_l;
        k->prev_raw_enc_r = m_r;
        k->enc_initialized = true;
        return;
    }

    /* Two's-complement wrap-safe signed delta */
    int32_t dl_raw = (int32_t)((uint32_t)m_l - (uint32_t)k->prev_raw_enc_l);
    int32_t dr_raw = (int32_t)((uint32_t)m_r - (uint32_t)k->prev_raw_enc_r);
    k->prev_raw_enc_l = m_l;
    k->prev_raw_enc_r = m_r;

    int64_t dl = (int64_t)dl_raw * (int64_t)p->left_dir;
    int64_t dr = (int64_t)dr_raw * (int64_t)p->right_dir;
    k->ticks_l += dl;
    k->ticks_r += dr;

    float m_per_tick = (OWT_PI * p->wheel_diameter_m) / (float)p->encoder_cpr;
    float ds_l = ((float)dl * m_per_tick) / p->left_trim;
    float ds_r = ((float)dr * m_per_tick) / p->right_trim;

    float ds = 0.5f * (ds_l + ds_r);
    float dtheta = (ds_r - ds_l) / p->wheel_track_m;
    float mid_yaw = k->odom_yaw_rad + 0.5f * dtheta;

    k->odom_x_m += ds * cosf(mid_yaw);
    k->odom_y_m += ds * sinf(mid_yaw);
    k->odom_yaw_rad = wrap_pi(k->odom_yaw_rad + dtheta);
    k->trip_distance_m += 0.5f * (fabsf(ds_l) + fabsf(ds_r));
}

void owt_kin_integrate_velocity(owt_kinematics_t *k, float vx_mps, float wz_radps, float dt_s) {
    if (!k || dt_s <= 0.0f || dt_s > 0.5f) return;
    float ds = vx_mps * dt_s;
    float dtheta = wz_radps * dt_s;
    float mid_yaw = k->odom_yaw_rad + 0.5f * dtheta;
    k->odom_x_m += ds * cosf(mid_yaw);
    k->odom_y_m += ds * sinf(mid_yaw);
    k->odom_yaw_rad = wrap_pi(k->odom_yaw_rad + dtheta);
    k->trip_distance_m += fabsf(ds);
}
