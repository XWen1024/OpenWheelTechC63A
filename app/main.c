#include "board_c63a_hw11.h"
#include "bsp_clock_time.h"
#include "bsp_watchdog_crash.h"
#include "bsp_gpio_io.h"
#include "bsp_uart_dma.h"
#include "bsp_can.h"
#include "bsp_adc.h"
#include "bsp_flash_ab.h"

#include "icm20948_drv.h"
#include "oled_ssd1306.h"
#include "indicator_drv.h"
#include "zlac8015d_drv.h"
#include "usb_gamepad_host.h"

#include "app_context.h"
#include "app_oled_ui.h"
#include "app_cli_console.h"
#include <string.h>
#include <math.h>

static owt_app_t g_app;

/* Static SRAM1 DMA transmit buffers (NEVER stack, NEVER CCMRAM!) */
static OWT_DMA_BUF uint8_t g_uart4_tx_buf[OWT_V2_MAX_FRAME];

static void put_le16(uint8_t *p, uint16_t v) {
    p[0] = (uint8_t)(v & 0xFFU);
    p[1] = (uint8_t)((v >> 8U) & 0xFFU);
}

static void put_le32(uint8_t *p, uint32_t v) {
    p[0] = (uint8_t)(v & 0xFFU);
    p[1] = (uint8_t)((v >> 8U) & 0xFFU);
    p[2] = (uint8_t)((v >> 16U) & 0xFFU);
    p[3] = (uint8_t)((v >> 24U) & 0xFFU);
}

static int16_t get_le16s(const uint8_t *p) {
    return (int16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8U));
}

/* ==================== UART4 Dual-Protocol RX (V1 + V2 simultaneous) ==================== */
static void process_uart4_rx(uint32_t now_ms) {
    uint8_t rx[128];
    uint32_t n = bsp_uart4_read(rx, sizeof(rx));
    for (uint32_t i = 0U; i < n; i++) {
        uint8_t b = rx[i];

        /* 1. Feed V1 parser (11B 0x7B..0x7D) */
        owt_v1_cmd_t v1;
        if (owt_v1_parser_feed(&g_app.v1_parser, b, &v1)) {
            if (v1.type == OWT_V1_CMD_VEL) {
                g_app.ros_last_rx_ms  = now_ms;
                g_app.ros_cmd_vx      = (float)v1.vx_mm_s / 1000.0f;
                g_app.ros_cmd_wz      = (float)v1.wz_mrad_s / 1000.0f;
                g_app.ros_cmd_is_zero = (v1.vx_mm_s == 0 && v1.wz_mrad_s == 0);
            } else if (v1.type == OWT_V1_CMD_RGB) {
                indicator_set_ros_rgb_override(v1.rgb_enable != 0U,
                                               v1.rgb_r, v1.rgb_g, v1.rgb_b, now_ms);
            } else if (v1.type == OWT_V1_CMD_IP) {
                memcpy(g_app.host_ip, v1.ip, 4U);
                g_app.host_ip_valid = true;
            }
        }

        /* 2. Feed V2 parser (0xA5 0x5A + CRC16-CCITT) */
        owt_v2_frame_t v2;
        if (owt_v2_parser_feed(&g_app.v2_parser, b, &v2)) {
            if (v2.msg_id == OWT_V2_CMD_SUBSCRIBE && v2.len >= 1U) {
                g_app.v2_stream_subscribed = (v2.payload[0] != 0U);
            } else if (v2.msg_id == OWT_V2_CMD_VEL && v2.len >= 4U) {
                int16_t vx_mm = get_le16s(&v2.payload[0]);
                int16_t wz_mr = get_le16s(&v2.payload[2]);
                g_app.ros_last_rx_ms  = now_ms;
                g_app.ros_cmd_vx      = (float)vx_mm / 1000.0f;
                g_app.ros_cmd_wz      = (float)wz_mr / 1000.0f;
                g_app.ros_cmd_is_zero = (vx_mm == 0 && wz_mr == 0);
            } else if (v2.msg_id == OWT_V2_CMD_CLEAR_FAULT) {
                g_app.motor_ops->request_clear_fault(&g_app.zlac_drv);
                (void)owt_safety_clear_faults(&g_app.safety, now_ms);
            } else if (v2.msg_id == OWT_V2_CMD_SET_INDICATOR && v2.len >= 4U) {
                indicator_set_ros_rgb_override(v2.payload[0] != 0U,
                                               v2.payload[1], v2.payload[2], v2.payload[3], now_ms);
            }
        }
    }
}

/* ==================== UART4 Telemetry TX (Pure V1 default, Opt-in V2) ==================== */
static void send_uart4_telemetry(uint32_t now_ms) {
    (void)now_ms;
    if (bsp_uart4_tx_busy()) return;

    const owt_params_t   *p   = &g_app.param_store.current;
    const owt_imu_data_t *imu = icm20948_get();

    bool send_v1 = (p->proto_mode != OWT_PROTO_V2_ONLY);
    bool send_v2 = (p->proto_mode != OWT_PROTO_V1_PURE) || g_app.v2_stream_subscribed;

    static uint8_t v2_div = 0U;
    bool emit_v2_now = send_v2 && (!send_v1 || ((v2_div++ & 1U) != 0U));

    if (!emit_v2_now && send_v1) {
        owt_v1_feedback_t fb;
        fb.flag_stop   = g_app.safety_out.v1_flag_stop;
        fb.vx_mm_s     = (int16_t)lroundf(g_app.last_twist_fb.vx_mps * 1000.0f);
        fb.vy_mm_s     = 0;
        fb.wz_mrad_s   = (int16_t)lroundf(g_app.last_twist_fb.wz_radps * 1000.0f);
        fb.accel_x_raw = imu->ax_raw;
        fb.accel_y_raw = imu->ay_raw;
        fb.accel_z_raw = imu->az_raw;
        fb.gyro_x_raw  = imu->gx_raw;
        fb.gyro_y_raw  = imu->gy_raw;
        fb.gyro_z_raw  = (p->imu_zero_gz_when_disarmed && fb.flag_stop == 0U) ? 0 : imu->gz_raw;
        fb.voltage_mv  = g_app.batt.bus_mv;

        owt_v1_encode_feedback(&fb, g_uart4_tx_buf);
        if (bsp_uart4_send_dma(g_uart4_tx_buf, OWT_V1_TX_LEN)) {
            g_app.uart4_tx_v1_frames++;
        }
    } else if (emit_v2_now) {
        /* Alternate V2 0x10 (Odom+Enc+AHRS) and 0x11 (Drive Health + Power + Safety) */
        static uint8_t v2_slot = 0U;
        uint8_t pl[32];
        size_t flen = 0U;

        if ((v2_slot++ & 1U) == 0U) {
            /* 0x10: vx_mm(i16), wz_mr(i16), enc_l(i32), enc_r(i32), roll/pitch/yaw_01deg(3*i16) = 18B */
            put_le16(&pl[0],  (uint16_t)(int16_t)lroundf(g_app.last_twist_fb.vx_mps * 1000.0f));
            put_le16(&pl[2],  (uint16_t)(int16_t)lroundf(g_app.last_twist_fb.wz_radps * 1000.0f));
            put_le32(&pl[4],  (uint32_t)g_app.motor_telem.enc_pos_l);
            put_le32(&pl[8],  (uint32_t)g_app.motor_telem.enc_pos_r);
            put_le16(&pl[12], (uint16_t)(int16_t)lroundf(g_app.ahrs.roll_deg * 10.0f));
            put_le16(&pl[14], (uint16_t)(int16_t)lroundf(g_app.ahrs.pitch_deg * 10.0f));
            put_le16(&pl[16], (uint16_t)(int16_t)lroundf(g_app.ahrs.yaw_deg * 10.0f));
            flen = owt_v2_encode(OWT_V2_MSG_ODOM_IMU, g_app.v2_tx_seq++, bsp_micros(),
                                 pl, 18U, g_uart4_tx_buf, sizeof(g_uart4_tx_buf));
        } else {
            /* 0x11: state(u8), flag_stop(u8), soc(u8), pe0(u8), bus_mv(u16), adc_mv(u16),
             *       cur_l_01a(i16), cur_r_01a(i16), zlac_err(u16), temp_01c(i16), flt_mask(u32) = 20B */
            pl[0] = (uint8_t)g_app.safety_out.state;
            pl[1] = g_app.safety_out.v1_flag_stop;
            pl[2] = g_app.batt.soc_pct;
            pl[3] = bsp_read_estop_raw_pin();
            put_le16(&pl[4],  g_app.batt.bus_mv);
            put_le16(&pl[6],  g_app.batt.adc_mv);
            put_le16(&pl[8],  (uint16_t)(int16_t)lroundf(g_app.motor_telem.phase_cur_l_a * 10.0f));
            put_le16(&pl[10], (uint16_t)(int16_t)lroundf(g_app.motor_telem.phase_cur_r_a * 10.0f));
            put_le16(&pl[12], (uint16_t)(g_app.motor_telem.error_code_raw & 0xFFFFU));
            put_le16(&pl[14], (uint16_t)g_app.motor_telem.driver_temp_01c);
            put_le32(&pl[16], g_app.safety_out.latched_faults);
            flen = owt_v2_encode(OWT_V2_MSG_DRIVE_HEALTH, g_app.v2_tx_seq++, bsp_micros(),
                                 pl, 20U, g_uart4_tx_buf, sizeof(g_uart4_tx_buf));
        }

        if (flen > 0U && bsp_uart4_send_dma(g_uart4_tx_buf, (uint16_t)flen)) {
            g_app.uart4_tx_v2_frames++;
        }
    }
}

/* ==================== 200 Hz IMU & Mahony AHRS Slot ==================== */
static void task_200hz_imu(void) {
    uint32_t t0 = bsp_micros();
    bool moving = (g_app.last_wheel_cmd.motor_l_rpm != 0 ||
                   g_app.last_wheel_cmd.motor_r_rpm != 0 ||
                   g_app.motor_telem.act_vel_l_01rpm > 5 ||
                   g_app.motor_telem.act_vel_l_01rpm < -5 ||
                   g_app.motor_telem.act_vel_r_01rpm > 5 ||
                   g_app.motor_telem.act_vel_r_01rpm < -5);

    icm20948_poll_200hz(&g_app.param_store.current, moving);
    const owt_imu_data_t *imu = icm20948_get();
    if (imu->online) {
        owt_ahrs_update(&g_app.ahrs,
                        imu->ax_mps2, imu->ay_mps2, imu->az_mps2,
                        imu->gx_rads, imu->gy_rads, imu->gz_rads,
                        OWT_IMU_DT_S);
#if OWT_ENABLE_USB_GAMEPAD
        usb_gamepad_feed_imu_200hz(imu->ax_mps2, imu->az_mps2, imu->gy_rads);
#endif
    }

    uint32_t dt = bsp_micros() - t0;
    if (dt > g_app.perf.imu_wcet_us) g_app.perf.imu_wcet_us = dt;
}

/* ==================== 100 Hz Deterministic Control & Safety Slot ==================== */
static void task_100hz_control(uint32_t now_ms) {
    uint32_t t0 = bsp_micros();
    const owt_params_t *p = &g_app.param_store.current;

    /* 1. Drain UART4 ROS2 commands & tick Universal Xbox USB Host */
    process_uart4_rx(now_ms);
    usb_gamepad_tick_100hz(p, now_ms);
    owt_gamepad_state_t *pad = usb_gamepad_state();

    /* Gamepad UI & fault-clear edges */
    if (pad->oled_page_delta != 0) {
        int32_t pg = (int32_t)g_app.oled_page + pad->oled_page_delta;
        if (pg < 0) pg = (int32_t)OWT_OLED_PAGE_COUNT - 1;
        if (pg >= (int32_t)OWT_OLED_PAGE_COUNT) pg = 0;
        g_app.oled_page = (uint8_t)pg;
        indicator_play_tone(OWT_TONE_CLICK, p->buzzer_mute != 0U);
    }
    if (pad->gear_changed_edge) {
        indicator_play_tone(OWT_TONE_GEAR_SHIFT, p->buzzer_mute != 0U);
        usb_gamepad_rumble_pulse(0U, 110U, 55U, now_ms);
    }
    if (pad->turbo_entered_edge) {
        indicator_play_tone(OWT_TONE_CLICK, p->buzzer_mute != 0U);
        usb_gamepad_rumble_pulse(170U, 140U, 110U, now_ms);
    }
    if (pad->clear_fault_edge) {
        g_app.motor_ops->request_clear_fault(&g_app.zlac_drv);
        if (owt_safety_clear_faults(&g_app.safety, now_ms)) {
            indicator_play_tone(OWT_TONE_CLEAR_OK, p->buzzer_mute != 0U);
            usb_gamepad_rumble_pulse(0U, 150U, 100U, now_ms);
        }
    }

    /* Expire bounded bench drive window automatically */
    if (g_app.bench_active && (int32_t)(now_ms - g_app.bench_until_ms) >= 0) {
        g_app.bench_active = false;
        g_app.bench_vx = 0.0f;
        g_app.bench_wz = 0.0f;
        g_app.bench_rpm_l = 0;
        g_app.bench_rpm_r = 0;
    }

    /* 2. Forward kinematics & odometry from latest motor feedback */
    g_app.motor_ops->get_telemetry(&g_app.zlac_drv, &g_app.motor_telem);
    g_app.last_twist_fb = owt_kin_forward(p,
                                          g_app.motor_telem.act_vel_l_01rpm,
                                          g_app.motor_telem.act_vel_r_01rpm);
    if (g_app.motor_telem.enc_pos_valid) {
        owt_kin_update_encoders(&g_app.kin, p,
                                g_app.motor_telem.enc_pos_l,
                                g_app.motor_telem.enc_pos_r);
    } else {
        owt_kin_integrate_velocity(&g_app.kin,
                                   g_app.last_twist_fb.vx_mps,
                                   g_app.last_twist_fb.wz_radps,
                                   OWT_CONTROL_DT_S);
    }

    /* 3. Safety Kernel step (E-stop, drive health, tilt/impact/stall/overcurrent, priority arbitration) */
    owt_can_stats_t cs;
    bsp_can2_get_stats(&cs);
    const owt_imu_data_t *imu = icm20948_get();

    owt_safety_in_t sin;
    memset(&sin, 0, sizeof(sin));
    sin.now_ms          = now_ms;
    sin.hw_mismatch     = !g_app.hw_ver_ok;
    sin.estop_raw_active= bsp_estop_debounced_active(now_ms);
    sin.ext_safety_trip = false; /* Extension PD12-15 opt-in (see docs/EXTENDING.md) */
    sin.drive_online    = g_app.motor_telem.online;
    sin.drive_ready     = g_app.motor_telem.ready;
    sin.drive_fault     = g_app.motor_telem.fault_active;
    sin.drive_err_code  = (uint16_t)(g_app.motor_telem.error_code_raw & 0xFFFFU);
    sin.can_busoff      = cs.bus_off;
    sin.batt_low_warn   = g_app.batt.low_warn;
    sin.batt_low_cutoff = g_app.batt.low_cutoff;

    sin.imu_ok          = imu->online;
    sin.imu_tilt_deg    = g_app.ahrs.tilt_deg;
    sin.imu_accel_g     = g_app.ahrs.accel_norm_g;
    sin.imu_gyro_z_rads = imu->gz_rads;
    sin.odom_wz_rads    = g_app.last_twist_fb.wz_radps;
    sin.cmd_rpm_l       = g_app.last_wheel_cmd.motor_l_rpm;
    sin.cmd_rpm_r       = g_app.last_wheel_cmd.motor_r_rpm;
    sin.act_01rpm_l     = g_app.motor_telem.act_vel_l_01rpm;
    sin.act_01rpm_r     = g_app.motor_telem.act_vel_r_01rpm;
    sin.phase_cur_l_a   = g_app.motor_telem.phase_cur_l_a;
    sin.phase_cur_r_a   = g_app.motor_telem.phase_cur_r_a;

    sin.ros_cmd_fresh   = (g_app.v1_parser.valid_frames > 0U || g_app.v2_parser.valid_frames > 0U) &&
                          ((now_ms - g_app.ros_last_rx_ms) <= p->host_timeout_ms);
    sin.ros_cmd_is_zero = g_app.ros_cmd_is_zero;
    sin.ros_vx          = g_app.ros_cmd_vx;
    sin.ros_wz          = g_app.ros_cmd_wz;

    sin.gamepad_connected    = pad->connected;
    sin.gamepad_drive_active = pad->drive_active;
    sin.gamepad_vx           = pad->cmd_vx_mps;
    sin.gamepad_wz           = pad->cmd_wz_radps;

    sin.bench_unlocked  = g_app.bench_unlocked;
    sin.bench_active    = g_app.bench_active;
    sin.bench_vx        = g_app.bench_vx;
    sin.bench_wz        = g_app.bench_wz;

    owt_safety_state_t prev_st = g_app.safety_out.state;
    g_app.safety_out = owt_safety_step(&g_app.safety, p, &sin);

    /* Audible & haptic transition feedback */
    if (g_app.safety_out.state == OWT_STATE_FAULT_LATCHED && prev_st != OWT_STATE_FAULT_LATCHED) {
        g_app.bench_active = false;
        if ((g_app.safety_out.active_faults & OWT_FAULT_ESTOP) != 0U) {
            indicator_play_tone(OWT_TONE_ESTOP_TRIP, p->buzzer_mute != 0U);
        } else {
            indicator_play_tone(OWT_TONE_FAULT, p->buzzer_mute != 0U);
        }
        usb_gamepad_rumble_pulse(255U, 255U, 260U, now_ms);
    }

    /* 4. Inverse kinematics & ramp-limited wheel command (Turbo boosts launch punch & crisp braking!) */
    if (g_app.safety_out.state == OWT_STATE_ACTIVE_BENCH &&
        g_app.bench_raw_rpm_mode && !g_app.safety_out.immediate_stop) {
        g_app.last_wheel_cmd.motor_l_rpm = g_app.bench_rpm_l;
        g_app.last_wheel_cmd.motor_r_rpm = g_app.bench_rpm_r;
        owt_kin_reset_ramp(&g_app.kin);
    } else {
        owt_params_t p_eff = *p;
        if (g_app.safety_out.state == OWT_STATE_ACTIVE_GAMEPAD && pad->turbo_active) {
            p_eff.accel_vx_mps2   = p->accel_vx_mps2 * 1.90f;   /* Snappy ~2.4 m/s^2 Turbo launch! */
            p_eff.decel_vx_mps2   = p->decel_vx_mps2 * 1.40f;   /* Crisp safe braking on release! */
            p_eff.accel_wz_radps2 = p->accel_wz_radps2 * 1.60f;
        }
        g_app.last_wheel_cmd = owt_kin_inverse(&g_app.kin, &p_eff,
                                               g_app.safety_out.target_vx,
                                               g_app.safety_out.target_wz,
                                               OWT_CONTROL_DT_S,
                                               g_app.safety_out.immediate_stop);
    }

    /* 5. Motor Driver Tick (non-blocking CANopen RPDO / async SDO) */
    g_app.motor_ops->tick(&g_app.zlac_drv, p, now_ms,
                          g_app.safety_out.allow_motor_enable,
                          g_app.last_wheel_cmd.motor_l_rpm,
                          g_app.last_wheel_cmd.motor_r_rpm);

    /* 6. Solid-state indicators, IMU/motion gamepad haptics & 1-page non-blocking OLED flush (~140us) */
    indicator_tick_100hz(now_ms, p, g_app.safety_out.state, g_app.safety_out.warnings);
#if OWT_ENABLE_USB_GAMEPAD
    usb_gamepad_update_haptics(now_ms, g_app.ahrs.accel_norm_g, g_app.ahrs.tilt_deg,
                               g_app.last_twist_fb.vx_mps,
                               g_app.safety_out.state == OWT_STATE_ACTIVE_GAMEPAD,
                               pad->turbo_active);
#endif

    uint32_t to = bsp_micros();
    oled_flush_step();
    uint32_t dto = bsp_micros() - to;
    if (dto > g_app.perf.oled_wcet_us) g_app.perf.oled_wcet_us = dto;

    /* 7. Feed IWDG ONLY after complete control cycle succeeds */
    bsp_watchdog_feed();

    uint32_t dt = bsp_micros() - t0;
    g_app.perf.ctrl_last_us = dt;
    if (dt > g_app.perf.ctrl_wcet_us) g_app.perf.ctrl_wcet_us = dt;
    if (dt > 9500U) g_app.perf.overrun_count++;
    g_app.perf.ctrl_ticks++;
}

/* ==================== 10 Hz Battery, OLED Redraw & UserKey Slot ==================== */
static void task_10hz_ui_power(uint32_t now_ms) {
    const owt_params_t *p = &g_app.param_store.current;

    uint16_t adc_mv = bsp_adc_get_battery_mv(p->adc_volt_scale);
    float cur_sum = fabsf(g_app.motor_telem.phase_cur_l_a) +
                    fabsf(g_app.motor_telem.phase_cur_r_a);
    owt_battery_update(&g_app.batt, p, adc_mv, g_app.motor_telem.bus_voltage_mv, cur_sum, 100U);

    /* UserKey (PD3): Single = Next Page, Double = Clear Faults, Long (1.2s) = Calibrate IMU Gyro */
    owt_key_event_t kev = bsp_key_poll(now_ms);
    if (kev == OWT_KEY_EVENT_SINGLE) {
        g_app.oled_page = (uint8_t)((g_app.oled_page + 1U) % OWT_OLED_PAGE_COUNT);
        indicator_play_tone(OWT_TONE_CLICK, p->buzzer_mute != 0U);
    } else if (kev == OWT_KEY_EVENT_DOUBLE) {
        g_app.motor_ops->request_clear_fault(&g_app.zlac_drv);
        if (owt_safety_clear_faults(&g_app.safety, now_ms)) {
            indicator_play_tone(OWT_TONE_CLEAR_OK, p->buzzer_mute != 0U);
        }
    } else if (kev == OWT_KEY_EVENT_LONG) {
        if (icm20948_start_gyro_cal()) {
            g_app.oled_page = 3U; /* Switch to IMU page so progress is visible */
            indicator_play_tone(OWT_TONE_GEAR_SHIFT, p->buzzer_mute != 0U);
        }
    }

    app_oled_render(&g_app);
}

/* ==================== Entry Point ==================== */
int main(void) {
    memset(&g_app, 0, sizeof(g_app));

    /* 1. Core MCU Clocks (HSE 8MHz -> SYSCLK 168MHz, DWT, TIM5 1us) & Reset/Crash Capture */
    bsp_clock_init();
    bsp_watchdog_crash_init();

    /* 2. Parameter Store Load from Flash A/B (Sector 6/7) */
    owt_param_store_init(&g_app.param_store, bsp_flash_ab_io());
    const owt_params_t *p = &g_app.param_store.current;

    /* 3. GPIO, E-Stop EXTI0, RGB PWM, ADC1 DMA, UART4 + USART1 DMA */
    bsp_gpio_init(p->estop_active_level);
    g_app.hw_ver_bits = bsp_read_hw_version_bits();
    g_app.hw_ver_ok   = (g_app.hw_ver_bits == 0U); /* HW_1_1 == 0b000 */

    bsp_adc_init();
    bsp_uarts_init(115200U, 115200U);
    indicator_init();

    /* 4. OLED Splash (crisp instant boot feedback) */
    oled_init();
    app_oled_show_splash(g_app.hw_ver_bits);

    /* 5. Pure Core Engines */
    owt_kin_init(&g_app.kin);
    owt_ahrs_init(&g_app.ahrs);
    owt_battery_init(&g_app.batt);
    owt_safety_init(&g_app.safety);
    owt_v1_parser_init(&g_app.v1_parser);
    owt_v2_parser_init(&g_app.v2_parser);

    /* 6. Hardware Drivers: IMU ICM20948, CAN1/2 + ZLAC8015D, Universal Xbox USB Host */
    (void)icm20948_init();
    (void)bsp_can_init(p->can2_timing_std != 0U);

    g_app.motor_ops = zlac8015d_get_ops();
    g_app.motor_ops->init(&g_app.zlac_drv, p);

#if OWT_ENABLE_USB_GAMEPAD
    usb_gamepad_init();
#endif

    /* 7. Seed initial ADC voltage before entering runtime loop */
    bsp_delay_ms(40U);
    uint16_t boot_mv = bsp_adc_get_battery_mv(p->adc_volt_scale);
    owt_battery_update(&g_app.batt, p, boot_mv, 0U, 0.0f, 100U);

    /* 8. CLI Console & Boot Complete */
    app_cli_init(&g_app);
    app_cli_print_banner(&g_app);
    owt_safety_finish_boot(&g_app.safety);
    indicator_play_tone(OWT_TONE_BOOT_OK, p->buzzer_mute != 0U);

    /* 9. Start 1000 ms Independent Hardware Watchdog (LSI) */
    bsp_watchdog_start(1000U);

    uint32_t next_200hz = bsp_millis();
    uint32_t next_100hz = next_200hz;
    uint32_t next_telem = next_200hz;
    uint32_t next_10hz  = next_200hz;

    while (1) {
        uint32_t loop_t0 = bsp_micros();
        uint32_t now_ms  = bsp_millis();
        g_app.uptime_ms  = now_ms;

        /* HIGHEST PRIORITY: Immediate hardware EXTI0 E-stop reaction (<1 ms) */
        if (bsp_estop_irq_triggered_consume()) {
            g_app.motor_ops->emergency_stop(&g_app.zlac_drv);
            owt_kin_reset_ramp(&g_app.kin);
            g_app.bench_active = false;
        }

        /* 200 Hz (5 ms): ICM20948 + Mahony AHRS */
        if ((int32_t)(now_ms - next_200hz) >= 0) {
            next_200hz += 5U;
            if ((int32_t)(now_ms - next_200hz) >= 25) next_200hz = now_ms + 5U;
            task_200hz_imu();
        }

        /* 100 Hz (10 ms): Safety Kernel, Kinematics, ZLAC8015D, USB Gamepad, Indicators, Paged OLED */
        if ((int32_t)(now_ms - next_100hz) >= 0) {
            next_100hz += 10U;
            if ((int32_t)(now_ms - next_100hz) >= 50) next_100hz = now_ms + 10U;
            task_100hz_control(now_ms);
        }

        /* Configurable 20 / 50 / 100 Hz: UART4 V1 (pure zero-noise) + opt-in V2 Telemetry */
        if ((int32_t)(now_ms - next_telem) >= 0) {
            uint8_t hz = g_app.param_store.current.telemetry_hz;
            uint32_t period_ms = (hz >= 100U) ? 10U : ((hz >= 50U) ? 20U : 50U);
            next_telem += period_ms;
            if ((int32_t)(now_ms - next_telem) >= (int32_t)(period_ms * 4U)) {
                next_telem = now_ms + period_ms;
            }
            send_uart4_telemetry(now_ms);
        }

        /* 10 Hz (100 ms): Battery SoC/Wh, UserKey, OLED Cockpit Render */
        if ((int32_t)(now_ms - next_10hz) >= 0) {
            next_10hz += 100U;
            if ((int32_t)(now_ms - next_10hz) >= 400) next_10hz = now_ms + 100U;
            task_10hz_ui_power(now_ms);
        }

        /* Continuous Idle: Non-blocking USART1 CLI, live CAN2 sniffer & fast USB Host poll */
#if OWT_ENABLE_USB_GAMEPAD
        usb_gamepad_poll_fast();
#endif
        app_cli_poll(&g_app);

        uint32_t loop_dt = bsp_micros() - loop_t0;
        if (loop_dt > g_app.perf.loop_wcet_us) g_app.perf.loop_wcet_us = loop_dt;
    }
}
