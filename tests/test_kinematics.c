#include <assert.h>
#include <stdio.h>
#include <math.h>
#include <stdlib.h>
#include "kinematics.h"

int main(void) {
    owt_params_t p;
    owt_params_set_defaults(&p);
    owt_kinematics_t k;
    owt_kin_init(&k);

    /* Ramp to 0.50 m/s over 1.0s (accel 1.2 m/s^2 -> reaches 0.50 m/s well within 1s) */
    owt_wheel_cmd_t cmd = {0};
    for (int i = 0; i < 100; i++) {
        cmd = owt_kin_inverse(&k, &p, 0.50f, 0.0f, 0.01f, false);
    }
    /* C = pi * 0.170 = 0.53407 m -> 0.50 m/s = 56.17 RPM; left_dir=+1, right_dir=-1 */
    assert(cmd.motor_l_rpm == 56);
    assert(cmd.motor_r_rpm == -56);

    /* Forward kinematics round-trip */
    owt_twist_fb_t fb = owt_kin_forward(&p, 562, -562);
    assert(fabsf(fb.vx_mps - 0.5002f) < 0.005f);
    assert(fabsf(fb.wz_radps) < 0.005f);

    /* Pure CCW rotation (+1.0 rad/s): right wheel forward (-RPM), left wheel backward (-RPM) */
    owt_kin_reset_ramp(&k);
    for (int i = 0; i < 100; i++) {
        cmd = owt_kin_inverse(&k, &p, 0.0f, 1.0f, 0.01f, false);
    }
    /* v_l = -0.2204 m/s -> -24.76 RPM; v_r = +0.2204 m/s -> phys_r = -25 RPM */
    assert(cmd.motor_l_rpm == -25);
    assert(cmd.motor_r_rpm == -25);
    fb = owt_kin_forward(&p, -248, -248);
    assert(fabsf(fb.vx_mps) < 0.005f);
    assert(fabsf(fb.wz_radps - 1.0f) < 0.02f);

    /* Immediate stop zeroes immediately */
    cmd = owt_kin_inverse(&k, &p, 1.0f, 1.0f, 0.01f, true);
    assert(cmd.motor_l_rpm == 0 && cmd.motor_r_rpm == 0);
    assert(fabsf(k.cur_vx_mps) < 1e-6f);

    /* 64-bit wrap-safe encoder odometry: 1 full forward revolution (4096 ticks) */
    owt_kin_reset_odom(&k);
    owt_kin_update_encoders(&k, &p, 2147483000, -2147483000);
    /* Wrap past INT32_MAX on left and INT32_MIN on right! */
    int32_t next_l = (int32_t)((uint32_t)2147483000 + 4096U);
    int32_t next_r = (int32_t)((uint32_t)(-2147483000) - 4096U);
    owt_kin_update_encoders(&k, &p, next_l, next_r);
    assert(k.ticks_l == 4096 && k.ticks_r == 4096);
    assert(fabsf(k.odom_x_m - 0.53407f) < 0.002f);
    assert(fabsf(k.odom_y_m) < 0.001f);
    assert(fabsf(k.trip_distance_m - 0.53407f) < 0.002f);

    printf("test_kinematics PASS\n");
    return 0;
}
