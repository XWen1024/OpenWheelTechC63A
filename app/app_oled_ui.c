#include "app_oled_ui.h"
#include "oled_ssd1306.h"
#include "bsp_gpio_io.h"
#include "bsp_can.h"
#include "bsp_watchdog_crash.h"
#include "usb_gamepad_host.h"
#include <stdio.h>
#include <string.h>
#include <math.h>

void app_oled_show_splash(uint8_t hw_ver_bits) {
    char line[32];
    oled_clear();
    oled_rect(0, 0, 128, 64, true);
    oled_fill_rect(2, 2, 124, 14, true);
    oled_draw_str6x8(7, 5, "OPENWHEELTECH C63A", true);
    snprintf(line, sizeof(line), "v%s  HW:%u", OWT_FW_VERSION_STR, (unsigned)hw_ver_bits);
    oled_draw_str6x8(14, 24, line, false);
    oled_draw_str6x8(14, 37, "STM32F407 @ 168MHz", false);
    oled_draw_str6x8(14, 50, "BOOTING SELF-TEST...", false);
    oled_commit();
    oled_flush_all_blocking();
}

static void draw_header_bar(const char *left_badge, const char *right_txt, bool alert_invert) {
    if (alert_invert) {
        oled_fill_rect(0, 0, 128, 10, true);
        oled_draw_str6x8(3, 1, left_badge, true);
        int16_t rw = (int16_t)(strlen(right_txt) * 6);
        oled_draw_str6x8(126 - rw, 1, right_txt, true);
    } else {
        /* Crisp solid state pill on left (NO pulsing dots!) */
        int16_t lw = (int16_t)(strlen(left_badge) * 6 + 4);
        oled_fill_rect(0, 0, lw, 9, true);
        oled_draw_str6x8(2, 1, left_badge, true);
        int16_t rw = (int16_t)(strlen(right_txt) * 6);
        oled_draw_str6x8(127 - rw, 1, right_txt, false);
        oled_hline(0, 10, 128, true);
    }
}

/* Page 0: COCKPIT HERO — Instant glanceable giant 24px telemetry */
static void render_page_hero(const owt_app_t *app) {
    char right[20];
    char big[20];
    char unit[12] = "";
    char sub[48];

    const owt_safety_out_t *so = &app->safety_out;
    const owt_params_t     *p  = &app->param_store.current;
    const owt_battery_t    *b  = &app->batt;
    const owt_gamepad_state_t *pad = usb_gamepad_state();

    const char *badge = "READY";
    bool is_fault = (so->state == OWT_STATE_FAULT_LATCHED);
    switch (so->state) {
        case OWT_STATE_BOOT_SELFTEST:  badge = "BOOT";  break;
        case OWT_STATE_WAIT_DRIVE:     badge = "WAIT";  break;
        case OWT_STATE_SAFE_DISARMED:  badge = "READY"; break;
        case OWT_STATE_ACTIVE_ROS:     badge = "ROS";   break;
        case OWT_STATE_ACTIVE_GAMEPAD:
            badge = pad->turbo_active ? "TURBO" : "XBOX";
            break;
        case OWT_STATE_ACTIVE_BENCH:   badge = "BENCH"; break;
        case OWT_STATE_FAULT_LATCHED:
            badge = ((so->active_faults & OWT_FAULT_ESTOP) != 0U) ? "E-STOP" : "FAULT";
            break;
    }

    if (pad->connected) {
        snprintf(right, sizeof(right), "PAD G%u 1/5", (unsigned)(pad->speed_gear + 1U));
    } else {
        snprintf(right, sizeof(right), "%u%% 1/5", (unsigned)b->soc_pct);
    }
    draw_header_bar(badge, right, is_fault);

    if (is_fault) {
        /* Unmistakable high-contrast inverted alert banner + exact root cause */
        char flabel[24];
        owt_safety_primary_fault_label(so->active_faults ? so->active_faults : so->latched_faults,
                                       flabel, sizeof(flabel));
        oled_fill_rect(4, 14, 120, 22, true);
        int16_t tw = (int16_t)(strlen(flabel) * 12);
        int16_t tx = (128 - tw) / 2;
        if (tx < 6) tx = 6;
        oled_draw_str12x16(tx, 17, flabel, true);

        if ((so->active_faults & OWT_FAULT_ESTOP) != 0U) {
            snprintf(sub, sizeof(sub), "PE0=%u (ACT=%u) RELEASE",
                     (unsigned)bsp_read_estop_raw_pin(), (unsigned)p->estop_active_level);
        } else if ((so->latched_faults & OWT_FAULT_DRIVE_ERROR) != 0U) {
            snprintf(sub, sizeof(sub), "ZLAC 603F=0x%04X",
                     (unsigned)(app->motor_telem.error_code_raw & 0xFFFFU));
        } else if ((so->latched_faults & OWT_FAULT_IMU_TILT) != 0U) {
            snprintf(sub, sizeof(sub), "TILT %.1f deg >%.0f",
                     (double)app->ahrs.tilt_deg, (double)p->tilt_limit_deg);
        } else {
            snprintf(sub, sizeof(sub), "2xKEY OR CLI CLEAR");
        }
        oled_draw_str6x8(2, 42, sub, false);

        snprintf(sub, sizeof(sub), "%.1fV  F:%04lX  S:%u",
                 (double)b->bus_mv / 1000.0,
                 (unsigned long)(so->latched_faults & 0xFFFFUL),
                 (unsigned)so->v1_flag_stop);
        oled_draw_str6x8(2, 54, sub, false);
        return;
    }

    /* Choose Hero metric */
    uint8_t mode = p->oled_hero_mode;
    bool moving = (fabsf(app->last_twist_fb.vx_mps) > 0.03f) ||
                  (fabsf(app->last_twist_fb.wz_radps) > 0.08f) ||
                  (app->last_wheel_cmd.motor_l_rpm != 0) ||
                  (app->last_wheel_cmd.motor_r_rpm != 0);

    if (mode == OWT_OLED_HERO_AUTO) {
        mode = moving ? OWT_OLED_HERO_SPEED : OWT_OLED_HERO_VOLT;
    }

    if (mode == OWT_OLED_HERO_SPEED) {
        snprintf(big, sizeof(big), "%.2f", (double)fabsf(app->last_twist_fb.vx_mps));
        snprintf(unit, sizeof(unit), "m/s");
    } else if (mode == OWT_OLED_HERO_SOC) {
        snprintf(big, sizeof(big), "%u%%", (unsigned)b->soc_pct);
    } else if (mode == OWT_OLED_HERO_POWER) {
        snprintf(big, sizeof(big), "%.0fW", (double)b->power_w);
    } else {
        snprintf(big, sizeof(big), "%.1fV", (double)b->bus_mv / 1000.0);
    }

    /* Center-align giant 24px hero number + optional crisp right unit */
    int16_t big_w  = oled_measure_big24(big);
    int16_t unit_w = (unit[0] != '\0') ? (int16_t)(strlen(unit) * 6 + 4) : 0;
    int16_t x0     = (128 - (big_w + unit_w)) / 2;
    if (x0 < 2) x0 = 2;
    int16_t x_end = oled_draw_big24(x0, 14, big);
    if (unit[0] != '\0') {
        oled_draw_str6x8(x_end + 2, 29, unit, false);
    }

    /* Crisp battery gauge bar (y=43..51) */
    oled_draw_bar(2, 43, 86, 9, b->soc_pct);
    snprintf(sub, sizeof(sub), "%3u%%", (unsigned)b->soc_pct);
    oled_draw_str6x8(94, 44, sub, false);

    /* Bottom telemetry footer (y=55..62) */
    if (moving) {
        int pw = (int)(b->power_w + 0.5f);
        if (pw > 9999) pw = 9999;
        snprintf(sub, sizeof(sub), "L:%+4d R:%+4d %dW",
                 (int)(app->motor_telem.act_vel_l_01rpm / 10),
                 (int)(app->motor_telem.act_vel_r_01rpm / 10),
                 pw);
    } else {
        const char *drv = app->motor_telem.online
                              ? (app->motor_telem.rpdo_active ? "RPDO" : "SDO")
                              : "NO-CAN";
        int wh10 = (int)(b->session_mwh / 100.0f);
        int cur10 = (int)(b->total_current_a * 10.0f + 0.5f);
        snprintf(sub, sizeof(sub), "%s %d.%dA %d.%dWh",
                 drv, cur10 / 10, cur10 % 10, wh10 / 10, wh10 % 10);
    }
    oled_draw_str6x8(2, 55, sub, false);
}

/* Page 1: ZLAC8015D Drive & Motor Telemetry */
static void render_page_drive(const owt_app_t *app) {
    char line[28];
    const owt_motor_telemetry_t *m = &app->motor_telem;
    draw_header_bar("DRIVE", "2/5", !m->online || m->fault_active);

    snprintf(line, sizeof(line), "%s v%u %s",
             m->online ? "ZLAC:ON" : "ZLAC:OFF",
             (unsigned)m->fw_version,
             m->rpdo_active ? "RPDO" : "SDO");
    oled_draw_str6x8(2, 13, line, false);

    snprintf(line, sizeof(line), "L:%+4d/%+4d %4.1fA",
             (int)app->last_wheel_cmd.motor_l_rpm,
             (int)(m->act_vel_l_01rpm / 10),
             (double)m->phase_cur_l_a);
    oled_draw_str6x8(2, 24, line, false);

    snprintf(line, sizeof(line), "R:%+4d/%+4d %4.1fA",
             (int)app->last_wheel_cmd.motor_r_rpm,
             (int)(m->act_vel_r_01rpm / 10),
             (double)m->phase_cur_r_a);
    oled_draw_str6x8(2, 34, line, false);

    snprintf(line, sizeof(line), "BUS:%.2fV  T:%.1fC",
             (double)m->bus_voltage_mv / 1000.0,
             (double)m->driver_temp_01c / 10.0);
    oled_draw_str6x8(2, 44, line, false);

    snprintf(line, sizeof(line), "ST:%04lX ER:%04lX",
             (unsigned long)(m->statusword_raw & 0xFFFFUL),
             (unsigned long)(m->error_code_raw & 0xFFFFUL));
    oled_draw_str6x8(2, 55, line, false);
}

/* Page 2: Safety Kernel, E-Stop & Blackbox */
static void render_page_safety(const owt_app_t *app) {
    char line[28];
    const owt_safety_out_t *so = &app->safety_out;
    draw_header_bar("SAFETY", "3/5", so->state == OWT_STATE_FAULT_LATCHED);

    snprintf(line, sizeof(line), "ST:%s FSTOP:%u",
             owt_safety_state_name(so->state), (unsigned)so->v1_flag_stop);
    oled_draw_str6x8(2, 13, line, false);

    snprintf(line, sizeof(line), "PE0:%u ACT:%u TRIP:%lu",
             (unsigned)bsp_read_estop_raw_pin(),
             (unsigned)app->param_store.current.estop_active_level,
             (unsigned long)app->safety.estop_trip_count);
    oled_draw_str6x8(2, 24, line, false);

    snprintf(line, sizeof(line), "FLT:%04lX WRN:%04lX",
             (unsigned long)(so->latched_faults & 0xFFFFUL),
             (unsigned long)(so->warnings & 0xFFFFUL));
    oled_draw_str6x8(2, 34, line, false);

    const owt_crash_record_t *cr = bsp_crash_get();
    snprintf(line, sizeof(line), "RST:%s BB:%lu",
             bsp_reset_reason_str(bsp_reset_reason()),
             (unsigned long)app->safety.bb_count);
    oled_draw_str6x8(2, 44, line, false);

    if (cr) {
        snprintf(line, sizeof(line), "HF PC:%08lX", (unsigned long)cr->pc);
    } else {
        snprintf(line, sizeof(line), "CRASH:NONE  IWDG:ON");
    }
    oled_draw_str6x8(2, 55, line, false);
}

/* Page 3: IMU Mahony AHRS & Odometry */
static void render_page_imu(const owt_app_t *app) {
    char line[28];
    const owt_imu_data_t *imu = icm20948_get();
    draw_header_bar("IMU/ODOM", "4/5", !imu->online);

    snprintf(line, sizeof(line), "R:%+5.1f P:%+5.1f",
             (double)app->ahrs.roll_deg, (double)app->ahrs.pitch_deg);
    oled_draw_str6x8(2, 13, line, false);

    snprintf(line, sizeof(line), "Y:%+6.1f TLT:%4.1f",
             (double)app->ahrs.yaw_deg, (double)app->ahrs.tilt_deg);
    oled_draw_str6x8(2, 24, line, false);

    snprintf(line, sizeof(line), "|A|:%.2fg PK:%.1fg",
             (double)app->ahrs.accel_norm_g, (double)app->ahrs.peak_impact_g);
    oled_draw_str6x8(2, 34, line, false);

    snprintf(line, sizeof(line), "X:%+5.2f Y:%+5.2fm",
             (double)app->kin.odom_x_m, (double)app->kin.odom_y_m);
    oled_draw_str6x8(2, 44, line, false);

    if (imu->calibrating) {
        snprintf(line, sizeof(line), "CAL GYRO %u/200...", (unsigned)imu->cal_progress);
    } else {
        snprintf(line, sizeof(line), "TRIP:%.1fm T:%.0fC",
                 (double)app->kin.trip_distance_m, (double)imu->temp_c);
    }
    oled_draw_str6x8(2, 55, line, false);
}

/* Page 4: System, Xbox USB Host, CAN2 & Host IP */
static void render_page_sys(const owt_app_t *app) {
    char line[28];
    const owt_gamepad_state_t *pad = usb_gamepad_state();
    owt_can_stats_t cs;
    bsp_can2_get_stats(&cs);

    draw_header_bar("SYSTEM", "5/5", false);

    snprintf(line, sizeof(line), "OWT v%s %s", OWT_FW_VERSION_STR, OWT_GIT_SHA_STR);
    oled_draw_str6x8(2, 13, line, false);

    if (pad->connected) {
        snprintf(line, sizeof(line), "PAD:%s G%u",
                 owt_gamepad_proto_name(pad->proto), (unsigned)(pad->speed_gear + 1U));
    } else {
        snprintf(line, sizeof(line), "PAD:NONE (USB-FS)");
    }
    oled_draw_str6x8(2, 24, line, false);

    snprintf(line, sizeof(line), "WCET:%luus CAN:%u/%u",
             (unsigned long)app->perf.ctrl_wcet_us, (unsigned)cs.tec, (unsigned)cs.rec);
    oled_draw_str6x8(2, 34, line, false);

    snprintf(line, sizeof(line), "ROS RX:%lu TX:%lu",
             (unsigned long)app->v1_parser.valid_frames,
             (unsigned long)app->uart4_tx_v1_frames);
    oled_draw_str6x8(2, 44, line, false);

    if (app->host_ip_valid) {
        snprintf(line, sizeof(line), "IP:%u.%u.%u.%u",
                 app->host_ip[0], app->host_ip[1], app->host_ip[2], app->host_ip[3]);
    } else {
        snprintf(line, sizeof(line), "UP:%lus BNK:%c",
                 (unsigned long)(app->uptime_ms / 1000U),
                 app->param_store.active_bank == 0U ? 'A' : 'B');
    }
    oled_draw_str6x8(2, 55, line, false);
}

void app_oled_render(const owt_app_t *app) {
    oled_clear();
    switch (app->oled_page % OWT_OLED_PAGE_COUNT) {
        case 0U: render_page_hero(app);   break;
        case 1U: render_page_drive(app);  break;
        case 2U: render_page_safety(app); break;
        case 3U: render_page_imu(app);    break;
        default: render_page_sys(app);    break;
    }
    oled_commit();
}
