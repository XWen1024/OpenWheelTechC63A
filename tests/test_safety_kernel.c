#include <assert.h>
#include <stdio.h>
#include <string.h>
#include <math.h>
#include "safety_kernel.h"

int main(void) {
    owt_params_t p;
    owt_params_set_defaults(&p);
    owt_safety_kernel_t sk;
    owt_safety_init(&sk);

    owt_safety_in_t in;
    memset(&in, 0, sizeof(in));
    in.imu_ok = true;
    in.imu_accel_g = 1.0f;

    /* 1. Boot -> WAIT_DRIVE when 26V/drive offline */
    owt_safety_finish_boot(&sk);
    in.now_ms = 100;
    owt_safety_out_t out = owt_safety_step(&sk, &p, &in);
    assert(out.state == OWT_STATE_WAIT_DRIVE && out.v1_flag_stop == 0 && !out.allow_motor_enable);

    /* 2. Drive comes online -> SAFE_DISARMED; zero-lock blocks non-zero ROS stream */
    in.drive_online = true; in.drive_ready = true;
    in.ros_cmd_fresh = true; in.ros_cmd_is_zero = false; in.ros_vx = 0.5f;
    in.now_ms = 110;
    out = owt_safety_step(&sk, &p, &in);
    assert(out.state == OWT_STATE_SAFE_DISARMED && out.v1_flag_stop == 1);
    in.now_ms = 120;
    out = owt_safety_step(&sk, &p, &in);
    assert(out.state == OWT_STATE_SAFE_DISARMED && (out.warnings & OWT_WARN_ZERO_LOCK));
    assert(fabsf(out.target_vx) < 1e-6f);

    /* 3. Zero command clears zero-lock, then ROS drives */
    in.ros_cmd_is_zero = true; in.ros_vx = 0.0f; in.now_ms = 130;
    out = owt_safety_step(&sk, &p, &in);
    assert(out.state == OWT_STATE_SAFE_DISARMED);
    in.ros_cmd_is_zero = false; in.ros_vx = 0.30f; in.now_ms = 140;
    out = owt_safety_step(&sk, &p, &in);
    assert(out.state == OWT_STATE_ACTIVE_ROS && fabsf(out.target_vx - 0.30f) < 1e-5f);

    /* 4. Gamepad deadman preempts ROS cleanly */
    in.gamepad_connected = true; in.gamepad_drive_active = true; in.gamepad_vx = 0.15f;
    in.now_ms = 150;
    out = owt_safety_step(&sk, &p, &in);
    assert(out.state == OWT_STATE_ACTIVE_GAMEPAD && fabsf(out.target_vx - 0.15f) < 1e-5f);

    /* 5. Physical E-stop preempts EVERYTHING immediately, v1_flag_stop=0 */
    in.estop_raw_active = true; in.now_ms = 160;
    out = owt_safety_step(&sk, &p, &in);
    assert(out.state == OWT_STATE_FAULT_LATCHED && out.v1_flag_stop == 0 && out.immediate_stop);
    assert(sk.estop_trip_count == 1 && sk.bb_count >= 1);

    /* Release E-stop while zero command -> flag_stop returns 1 so LINKv2 sees release */
    in.estop_raw_active = false; in.gamepad_drive_active = false; in.ros_cmd_is_zero = true; in.ros_vx = 0.0f;
    in.now_ms = 170;
    out = owt_safety_step(&sk, &p, &in);
    assert(out.state == OWT_STATE_SAFE_DISARMED && out.v1_flag_stop == 1);

    /* 6. Bench mode inhibits yaw-slip false trip when wheels spin lifted */
    in.bench_unlocked = true; in.bench_active = true; in.bench_wz = 1.0f;
    in.odom_wz_rads = 1.0f; in.imu_gyro_z_rads = 0.0f;
    for (int i = 0; i < 100; i++) {
        in.now_ms += 10;
        out = owt_safety_step(&sk, &p, &in);
        assert(out.state != OWT_STATE_FAULT_LATCHED);
    }

    /* 7. IMU tilt > 35 deg latches FAULT and requires explicit clear after upright */
    in.bench_active = false; in.imu_tilt_deg = 45.0f; in.now_ms += 10;
    out = owt_safety_step(&sk, &p, &in);
    assert(out.state == OWT_STATE_FAULT_LATCHED && (out.latched_faults & OWT_FAULT_IMU_TILT));
    in.imu_tilt_deg = 2.0f; in.now_ms += 10;
    out = owt_safety_step(&sk, &p, &in);
    assert(out.state == OWT_STATE_FAULT_LATCHED); /* Stays latched! */
    assert(owt_safety_clear_faults(&sk, in.now_ms));
    assert(sk.state == OWT_STATE_SAFE_DISARMED);

    printf("test_safety_kernel PASS\n");
    return 0;
}
