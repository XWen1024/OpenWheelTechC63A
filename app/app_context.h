#ifndef OWT_APP_CONTEXT_H
#define OWT_APP_CONTEXT_H

#include <stdint.h>
#include <stdbool.h>
#include "owt_config.h"
#include "param_store.h"
#include "kinematics.h"
#include "ahrs_mahony.h"
#include "battery_soc.h"
#include "safety_kernel.h"
#include "proto_v1_c63a.h"
#include "proto_v2_link.h"
#include "zlac8015d_drv.h"
#include "icm20948_drv.h"
#include "gamepad_parser.h"
#include "cli_engine.h"

typedef struct {
    uint32_t imu_wcet_us;
    uint32_t ctrl_wcet_us;
    uint32_t oled_wcet_us;
    uint32_t loop_wcet_us;
    uint32_t ctrl_last_us;
    uint32_t ctrl_ticks;
    uint32_t overrun_count;
} owt_perf_stats_t;

typedef struct {
    /* Core modules */
    owt_param_store_t   param_store;
    owt_kinematics_t    kin;
    owt_ahrs_t          ahrs;
    owt_battery_t       batt;
    owt_safety_kernel_t safety;
    owt_safety_out_t    safety_out;

    /* Motor driver (pluggable via owt_motor_ops_t) */
    const owt_motor_ops_t *motor_ops;
    owt_zlac_drv_t         zlac_drv;
    owt_motor_telemetry_t  motor_telem;

    /* Protocols on UART4 */
    owt_v1_parser_t     v1_parser;
    owt_v2_parser_t     v2_parser;
    uint32_t            uart4_tx_v1_frames;
    uint32_t            uart4_tx_v2_frames;
    uint16_t            v2_tx_seq;
    bool                v2_stream_subscribed;
    uint8_t             host_ip[4];
    bool                host_ip_valid;

    /* Latest ROS velocity command */
    uint32_t            ros_last_rx_ms;
    float               ros_cmd_vx;
    float               ros_cmd_wz;
    bool                ros_cmd_is_zero;

    /* Bench drive override (CLI explicitly unlocked, bounded duration) */
    bool                bench_unlocked;
    bool                bench_active;
    bool                bench_raw_rpm_mode;
    float               bench_vx;
    float               bench_wz;
    int16_t             bench_rpm_l;
    int16_t             bench_rpm_r;
    uint32_t            bench_until_ms;

    /* Latest wheel command & forward kinematics feedback */
    owt_wheel_cmd_t     last_wheel_cmd;
    owt_twist_fb_t      last_twist_fb;

    /* Hardware identity & UI */
    uint8_t             hw_ver_bits;
    bool                hw_ver_ok;
    uint8_t             oled_page; /* 0..4 */
    uint32_t            uptime_ms;
    owt_perf_stats_t    perf;
} owt_app_t;

#endif /* OWT_APP_CONTEXT_H */
