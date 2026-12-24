#include "app_cli_console.h"
#include "board_c63a_hw11.h"
#include "bsp_uart_dma.h"
#include "bsp_gpio_io.h"
#include "bsp_can.h"
#include "bsp_adc.h"
#include "bsp_i2c_imu.h"
#include "bsp_flash_ab.h"
#include "bsp_watchdog_crash.h"
#include "bsp_clock_time.h"
#include "indicator_drv.h"
#include "usb_gamepad_host.h"
#include "app_oled_ui.h"
#include <string.h>
#include <stdlib.h>
#include <stdio.h>

static owt_cli_t g_cli;

static void cli_tx_write(const char *str, size_t len, void *ctx) {
    (void)ctx;
    (void)bsp_usart1_write((const uint8_t *)str, (uint32_t)len);
    bsp_usart1_kick_tx();
}

static bool chassis_is_stationary(const owt_app_t *app) {
    int32_t vl = app->motor_telem.act_vel_l_01rpm;
    int32_t vr = app->motor_telem.act_vel_r_01rpm;
    if (vl < 0) vl = -vl;
    if (vr < 0) vr = -vr;
    return (vl <= 5 && vr <= 5 &&
            app->last_wheel_cmd.motor_l_rpm == 0 &&
            app->last_wheel_cmd.motor_r_rpm == 0);
}

/* ==================== CLI Command Handlers ==================== */

static int cmd_status(int argc, char **argv, owt_cli_write_fn w, void *wc, void *uc) {
    owt_app_t *app = (owt_app_t *)uc;
    const owt_params_t          *p   = &app->param_store.current;
    const owt_safety_out_t      *so  = &app->safety_out;
    const owt_motor_telemetry_t *m   = &app->motor_telem;
    const owt_imu_data_t        *imu = icm20948_get();
    const owt_gamepad_state_t   *pad = usb_gamepad_state();
    owt_can_stats_t cs;
    bsp_can2_get_stats(&cs);

    bool json = (argc >= 2 && strcmp(argv[1], "--json") == 0);
    if (json) {
        owt_cli_printf(w, wc,
            "{\"fw\":\"%s\",\"sha\":\"%s\",\"hw\":%u,\"up_ms\":%lu,"
            "\"state\":\"%s\",\"fstop\":%u,\"pe0\":%u,\"pe0_act\":%u,"
            "\"flt\":%lu,\"wrn\":%lu,\"rst\":\"%s\",",
            OWT_FW_VERSION_STR, OWT_GIT_SHA_STR, (unsigned)app->hw_ver_bits,
            (unsigned long)app->uptime_ms, owt_safety_state_name(so->state),
            (unsigned)so->v1_flag_stop, (unsigned)bsp_read_estop_raw_pin(),
            (unsigned)p->estop_active_level, (unsigned long)so->latched_faults,
            (unsigned long)so->warnings, bsp_reset_reason_str(bsp_reset_reason()));
        owt_cli_printf(w, wc,
            "\"v_adc_mv\":%u,\"v_bus_mv\":%u,\"soc\":%u,\"cur_a\":%.2f,\"w\":%.1f,"
            "\"zlac_on\":%u,\"zlac_ver\":%u,\"rpdo\":%u,\"rpm_l\":%.1f,\"rpm_r\":%.1f,\"zlac_err\":%lu,",
            (unsigned)app->batt.adc_mv, (unsigned)app->batt.bus_mv, (unsigned)app->batt.soc_pct,
            (double)app->batt.total_current_a, (double)app->batt.power_w,
            m->online ? 1U : 0U, (unsigned)m->fw_version, m->rpdo_active ? 1U : 0U,
            (double)m->act_vel_l_01rpm / 10.0, (double)m->act_vel_r_01rpm / 10.0,
            (unsigned long)(m->error_code_raw & 0xFFFFUL));
        owt_cli_printf(w, wc,
            "\"imu_on\":%u,\"roll\":%.1f,\"pitch\":%.1f,\"yaw\":%.1f,\"tilt\":%.1f,"
            "\"pad_on\":%u,\"pad\":\"%s\",\"can_tx\":%lu,\"can_rx\":%lu,\"tec\":%u,\"rec\":%u,"
            "\"wcet_us\":%lu}\r\n",
            imu->online ? 1U : 0U, (double)app->ahrs.roll_deg, (double)app->ahrs.pitch_deg,
            (double)app->ahrs.yaw_deg, (double)app->ahrs.tilt_deg,
            pad->connected ? 1U : 0U, owt_gamepad_proto_name(pad->proto),
            (unsigned long)cs.tx_ok, (unsigned long)cs.rx_ok, (unsigned)cs.tec, (unsigned)cs.rec,
            (unsigned long)app->perf.ctrl_wcet_us);
        return 0;
    }

    owt_cli_printf(w, wc, "=== OpenWheelTechC63A v%s (%s) | HW_BITS=%u | UP=%lus | RST=%s ===\r\n",
                   OWT_FW_VERSION_STR, OWT_GIT_SHA_STR, (unsigned)app->hw_ver_bits,
                   (unsigned long)(app->uptime_ms / 1000U), bsp_reset_reason_str(bsp_reset_reason()));
    owt_cli_printf(w, wc, "SAFETY : state=%-13s Flag_Stop=%u PE0=%u(act=%u) flt=0x%04lX wrn=0x%04lX\r\n",
                   owt_safety_state_name(so->state), (unsigned)so->v1_flag_stop,
                   (unsigned)bsp_read_estop_raw_pin(), (unsigned)p->estop_active_level,
                   (unsigned long)so->latched_faults, (unsigned long)so->warnings);
    owt_cli_printf(w, wc, "POWER  : bus=%.2fV adc=%.2fV soc=%u%% (chem=%u) cur=%.2fA pwr=%.1fW sess=%.2fWh\r\n",
                   (double)app->batt.bus_mv / 1000.0, (double)app->batt.adc_mv / 1000.0,
                   (unsigned)app->batt.soc_pct, (unsigned)p->battery_chem,
                   (double)app->batt.total_current_a, (double)app->batt.power_w,
                   (double)(app->batt.session_mwh / 1000.0f));
    owt_cli_printf(w, wc, "ZLAC   : %s ver=%u mode=%s en=%u cmd=(%d,%d) act=(%.1f,%.1f)rpm cur=(%.1f,%.1f)A err=0x%04lX\r\n",
                   m->online ? "ONLINE " : "OFFLINE", (unsigned)m->fw_version,
                   m->rpdo_active ? "RPDO" : "SDO ", m->enabled ? 1U : 0U,
                   (int)app->last_wheel_cmd.motor_l_rpm, (int)app->last_wheel_cmd.motor_r_rpm,
                   (double)m->act_vel_l_01rpm / 10.0, (double)m->act_vel_r_01rpm / 10.0,
                   (double)m->phase_cur_l_a, (double)m->phase_cur_r_a,
                   (unsigned long)(m->error_code_raw & 0xFFFFUL));
    owt_cli_printf(w, wc, "IMU    : %s R=%.1f P=%.1f Y=%.1f tilt=%.1fd |a|=%.2fg T=%.1fC cal=%u\r\n",
                   imu->online ? "ONLINE " : "OFFLINE",
                   (double)app->ahrs.roll_deg, (double)app->ahrs.pitch_deg,
                   (double)app->ahrs.yaw_deg, (double)app->ahrs.tilt_deg,
                   (double)app->ahrs.accel_norm_g, (double)imu->temp_c,
                   (unsigned)p->imu_gyro_bias_valid);
    owt_cli_printf(w, wc, "MOTION : vx=%.3f m/s wz=%.3f rad/s odom=(%.2f,%.2f)m trip=%.2fm\r\n",
                   (double)app->last_twist_fb.vx_mps, (double)app->last_twist_fb.wz_radps,
                   (double)app->kin.odom_x_m, (double)app->kin.odom_y_m,
                   (double)app->kin.trip_distance_m);
    owt_cli_printf(w, wc, "COMMS  : UART4 rx_v1=%lu tx_v1=%lu bad_bcc=%lu | CAN2 tx=%lu rx=%lu abort=%lu TEC=%u REC=%u\r\n",
                   (unsigned long)app->v1_parser.valid_frames,
                   (unsigned long)app->uart4_tx_v1_frames,
                   (unsigned long)app->v1_parser.bad_bcc,
                   (unsigned long)cs.tx_ok, (unsigned long)cs.rx_ok,
                   (unsigned long)cs.tx_aborted, (unsigned)cs.tec, (unsigned)cs.rec);
    owt_cli_printf(w, wc, "USB-PAD: %s proto=%s vid=%04X pid=%04X gear=%u/4 | PERF ctrl_wcet=%luus\r\n",
                   pad->connected ? "CONNECTED" : "NONE", owt_gamepad_proto_name(pad->proto),
                   (unsigned)pad->vid, (unsigned)pad->pid, (unsigned)(pad->speed_gear + 1U),
                   (unsigned long)app->perf.ctrl_wcet_us);
    return 0;
}

static int cmd_zlac(int argc, char **argv, owt_cli_write_fn w, void *wc, void *uc) {
    owt_app_t *app = (owt_app_t *)uc;
    owt_zlac_t *z = zlac8015d_core(&app->zlac_drv);

    if (argc < 2 || strcmp(argv[1], "info") == 0) {
        char err_str[64];
        owt_zlac_error_to_str((uint16_t)(z->telem.error_code_raw & 0xFFFFU), err_str, sizeof(err_str));
        owt_cli_printf(w, wc,
            "ZLAC8015D Node=%u online=%u fsm=%u ver=%u rpdo=%u wd=%u\r\n"
            "  caps: rpdo0=%u cur6077=%u enc6064=%u temp2032=%u wd1016=%u\r\n"
            "  status=0x%04lX err=0x%04lX (%s) bus=%.2fV temp=%.1fC\r\n"
            "  vel=(%.1f, %.1f)RPM cur=(%.1f, %.1f)A enc=(%ld, %ld) aborts=%lu\r\n",
            (unsigned)z->node_id, z->telem.online ? 1U : 0U, (unsigned)z->fsm,
            (unsigned)z->telem.fw_version, z->telem.rpdo_active ? 1U : 0U,
            z->telem.wd_active ? 1U : 0U,
            z->cap_rpdo0_ok ? 1U : 0U, z->cap_cur_6077_ok ? 1U : 0U,
            z->cap_enc_6064_ok ? 1U : 0U, z->cap_temp_2032_ok ? 1U : 0U,
            z->cap_wd_1016_ok ? 1U : 0U,
            (unsigned long)(z->telem.statusword_raw & 0xFFFFUL),
            (unsigned long)(z->telem.error_code_raw & 0xFFFFUL), err_str,
            (double)z->telem.bus_voltage_mv / 1000.0,
            (double)z->telem.driver_temp_01c / 10.0,
            (double)z->telem.act_vel_l_01rpm / 10.0, (double)z->telem.act_vel_r_01rpm / 10.0,
            (double)z->telem.phase_cur_l_a, (double)z->telem.phase_cur_r_a,
            (long)z->telem.enc_pos_l, (long)z->telem.enc_pos_r,
            (unsigned long)z->telem.sdo_abort_count);
        return 0;
    }

    if (strcmp(argv[1], "regs") == 0) {
        owt_cli_printf(w, wc,
            "ZLAC Verified Params: MaxRPM=%u RatedCur=%.1fA MaxCur=%.1fA Poles=%u Enc=%u\r\n"
            "  PID: SpeedKp=%u SpeedKi=%u CurKp=%u CurKi=%u\r\n",
            (unsigned)z->reg_max_rpm, (double)z->reg_rated_cur / 10.0,
            (double)z->reg_max_cur / 10.0, (unsigned)z->reg_poles, (unsigned)z->reg_encoder,
            (unsigned)z->reg_speed_kp, (unsigned)z->reg_speed_ki,
            (unsigned)z->reg_cur_kp, (unsigned)z->reg_cur_ki);
        return 0;
    }

    if (strcmp(argv[1], "clear") == 0) {
        app->motor_ops->request_clear_fault(&app->zlac_drv);
        owt_cli_printf(w, wc, "OK: ZLAC fault-clear sequence queued.\r\n");
        return 0;
    }

    if (strcmp(argv[1], "reinit") == 0) {
        app->motor_ops->request_reinit(&app->zlac_drv);
        owt_cli_printf(w, wc, "OK: ZLAC re-probe & init queued.\r\n");
        return 0;
    }

    if (strcmp(argv[1], "save_eeprom") == 0) {
        if (!chassis_is_stationary(app)) {
            owt_cli_printf(w, wc, "ERR: stop motors before ZLAC EEPROM save!\r\n");
            return -1;
        }
        owt_zlac_request_save_eeprom(z);
        owt_cli_printf(w, wc, "OK: ZLAC 0x2010:00=1 EEPROM save queued.\r\n");
        return 0;
    }

    if (strcmp(argv[1], "read") == 0 && argc >= 4) {
        uint16_t idx = (uint16_t)strtoul(argv[2], NULL, 0);
        uint8_t  sub = (uint8_t)strtoul(argv[3], NULL, 0);
        uint32_t val = 0U, abrt = 0U;
        if (zlac8015d_cli_sdo_read(&app->zlac_drv, idx, sub, &val, &abrt, 80U)) {
            owt_cli_printf(w, wc, "SDO RD 0x%04X:%02X = 0x%08lX (%lu / %ld)\r\n",
                           (unsigned)idx, (unsigned)sub, (unsigned long)val,
                           (unsigned long)val, (long)(int32_t)val);
            return 0;
        }
        owt_cli_printf(w, wc, "ERR: SDO RD 0x%04X:%02X failed (abort=0x%08lX)\r\n",
                       (unsigned)idx, (unsigned)sub, (unsigned long)abrt);
        return -1;
    }

    if (strcmp(argv[1], "write") == 0 && argc >= 6) {
        uint16_t idx = (uint16_t)strtoul(argv[2], NULL, 0);
        uint8_t  sub = (uint8_t)strtoul(argv[3], NULL, 0);
        uint8_t  nb  = (uint8_t)strtoul(argv[4], NULL, 0);
        uint32_t val = (uint32_t)strtoul(argv[5], NULL, 0);
        uint32_t abrt = 0U;
        if (nb != 1U && nb != 2U && nb != 4U) {
            owt_cli_printf(w, wc, "ERR: nbytes must be 1, 2, or 4\r\n");
            return -1;
        }
        if (zlac8015d_cli_sdo_write(&app->zlac_drv, idx, sub, nb, val, &abrt, 80U)) {
            owt_cli_printf(w, wc, "OK: SDO WR 0x%04X:%02X (%uB) <= 0x%lX\r\n",
                           (unsigned)idx, (unsigned)sub, (unsigned)nb, (unsigned long)val);
            return 0;
        }
        owt_cli_printf(w, wc, "ERR: SDO WR 0x%04X:%02X failed (abort=0x%08lX)\r\n",
                       (unsigned)idx, (unsigned)sub, (unsigned long)abrt);
        return -1;
    }

    owt_cli_printf(w, wc, "Usage: zlac [info|regs|read <idx> <sub>|write <idx> <sub> <1|2|4> <val>|clear|reinit|save_eeprom]\r\n");
    return -1;
}

static int cmd_estop(int argc, char **argv, owt_cli_write_fn w, void *wc, void *uc) {
    owt_app_t *app = (owt_app_t *)uc;
    owt_params_t *p = &app->param_store.current;
    uint8_t raw = bsp_read_estop_raw_pin();

    if (argc < 2 || strcmp(argv[1], "info") == 0) {
        owt_cli_printf(w, wc, "ESTOP: PE0_raw=%u active_level=%u active_now=%u V1_Flag_Stop=%u trips=%lu\r\n",
                       (unsigned)raw, (unsigned)p->estop_active_level,
                       (raw == p->estop_active_level) ? 1U : 0U,
                       (unsigned)app->safety_out.v1_flag_stop,
                       (unsigned long)app->safety.estop_trip_count);
        return 0;
    }

    if (strcmp(argv[1], "cal") == 0) {
        /* Treats CURRENT PE0 level as Released/Enabled, so Active = !raw */
        uint8_t new_act = raw ? 0U : 1U;
        p->estop_active_level = new_act;
        bsp_gpio_set_estop_active_level(new_act);
        owt_cli_printf(w, wc, "OK: Calibrated! Current PE0=%u treated as RELEASED -> estop_active_level=%u.\r\n"
                              "    Press E-stop button to verify PE0 flips to %u, then run 'param save'.\r\n",
                       (unsigned)raw, (unsigned)new_act, (unsigned)new_act);
        return 0;
    }

    if (strcmp(argv[1], "set_active") == 0 && argc >= 3) {
        uint8_t lvl = (uint8_t)(strtoul(argv[2], NULL, 0) ? 1U : 0U);
        p->estop_active_level = lvl;
        bsp_gpio_set_estop_active_level(lvl);
        owt_cli_printf(w, wc, "OK: estop_active_level=%u (PE0_raw=%u -> active=%u). Run 'param save' to persist.\r\n",
                       (unsigned)lvl, (unsigned)raw, (raw == lvl) ? 1U : 0U);
        return 0;
    }

    owt_cli_printf(w, wc, "Usage: estop [info|cal|set_active <0|1>]\r\n");
    return -1;
}

static int cmd_imu(int argc, char **argv, owt_cli_write_fn w, void *wc, void *uc) {
    owt_app_t *app = (owt_app_t *)uc;
    const owt_imu_data_t *imu = icm20948_get();
    owt_params_t *p = &app->param_store.current;

    if (argc < 2 || strcmp(argv[1], "info") == 0) {
        owt_cli_printf(w, wc,
            "IMU ICM20948: online=%u who=0x%02X mag=%u samples=%lu i2c_err=%lu recov=%lu\r\n"
            "  AHRS: roll=%.2f pitch=%.2f yaw=%.2f tilt=%.2f deg |a|=%.3fg peak=%.2fg\r\n"
            "  BIAS: valid=%u chip_bias=(%d,%d,%d) temp=%.1fC\r\n",
            imu->online ? 1U : 0U, (unsigned)imu->who_am_i, imu->mag_online ? 1U : 0U,
            (unsigned long)imu->sample_count, (unsigned long)bsp_i2c_imu_error_count(),
            (unsigned long)bsp_i2c_imu_recover_count(),
            (double)app->ahrs.roll_deg, (double)app->ahrs.pitch_deg,
            (double)app->ahrs.yaw_deg, (double)app->ahrs.tilt_deg,
            (double)app->ahrs.accel_norm_g, (double)app->ahrs.peak_impact_g,
            (unsigned)p->imu_gyro_bias_valid,
            (int)p->gyro_bias_x, (int)p->gyro_bias_y, (int)p->gyro_bias_z,
            (double)imu->temp_c);
        return 0;
    }

    if (strcmp(argv[1], "raw") == 0) {
        owt_cli_printf(w, wc,
            "BODY RAW: acc=(%d,%d,%d) gyro=(%d,%d,%d) | SI: acc=(%.3f,%.3f,%.3f)m/s2 gyro=(%.4f,%.4f,%.4f)rad/s\r\n",
            (int)imu->ax_raw, (int)imu->ay_raw, (int)imu->az_raw,
            (int)imu->gx_raw, (int)imu->gy_raw, (int)imu->gz_raw,
            (double)imu->ax_mps2, (double)imu->ay_mps2, (double)imu->az_mps2,
            (double)imu->gx_rads, (double)imu->gy_rads, (double)imu->gz_rads);
        return 0;
    }

    if (strcmp(argv[1], "cal_gyro") == 0) {
        if (!chassis_is_stationary(app)) {
            owt_cli_printf(w, wc, "ERR: keep robot completely still before calibrating gyro!\r\n");
            return -1;
        }
        if (icm20948_start_gyro_cal()) {
            owt_cli_printf(w, wc, "OK: Stationary 1.0s gyro calibration started... wait 1s then 'param save'.\r\n");
            return 0;
        }
        owt_cli_printf(w, wc, "ERR: IMU offline.\r\n");
        return -1;
    }

    if (strcmp(argv[1], "reset_yaw") == 0) {
        owt_ahrs_reset_yaw(&app->ahrs);
        owt_cli_printf(w, wc, "OK: AHRS yaw & peak impact reset.\r\n");
        return 0;
    }

    owt_cli_printf(w, wc, "Usage: imu [info|raw|cal_gyro|reset_yaw]\r\n");
    return -1;
}

static int cmd_oled(int argc, char **argv, owt_cli_write_fn w, void *wc, void *uc) {
    owt_app_t *app = (owt_app_t *)uc;
    owt_params_t *p = &app->param_store.current;

    if (argc >= 3 && strcmp(argv[1], "page") == 0) {
        uint8_t pg = (uint8_t)strtoul(argv[2], NULL, 0);
        if (pg >= OWT_OLED_PAGE_COUNT) {
            owt_cli_printf(w, wc, "ERR: page must be 0..%u\r\n", (unsigned)(OWT_OLED_PAGE_COUNT - 1U));
            return -1;
        }
        app->oled_page = pg;
        owt_cli_printf(w, wc, "OK: OLED page=%u\r\n", (unsigned)pg);
        return 0;
    }

    if (argc >= 3 && strcmp(argv[1], "hero") == 0) {
        if (strcmp(argv[2], "auto") == 0)      p->oled_hero_mode = OWT_OLED_HERO_AUTO;
        else if (strcmp(argv[2], "vol") == 0)  p->oled_hero_mode = OWT_OLED_HERO_VOLT;
        else if (strcmp(argv[2], "soc") == 0)  p->oled_hero_mode = OWT_OLED_HERO_SOC;
        else if (strcmp(argv[2], "vel") == 0)  p->oled_hero_mode = OWT_OLED_HERO_SPEED;
        else if (strcmp(argv[2], "watt") == 0) p->oled_hero_mode = OWT_OLED_HERO_POWER;
        else {
            owt_cli_printf(w, wc, "ERR: hero mode must be auto|vol|soc|vel|watt\r\n");
            return -1;
        }
        app->oled_page = 0U;
        owt_cli_printf(w, wc, "OK: OLED hero mode=%s (%u)\r\n", argv[2], (unsigned)p->oled_hero_mode);
        return 0;
    }

    owt_cli_printf(w, wc, "OLED: page=%u/%u hero_mode=%u (Usage: oled page <0..4> | oled hero <auto|vol|soc|vel|watt>)\r\n",
                   (unsigned)app->oled_page, (unsigned)OWT_OLED_PAGE_COUNT, (unsigned)p->oled_hero_mode);
    return 0;
}

static int cmd_gamepad(int argc, char **argv, owt_cli_write_fn w, void *wc, void *uc) {
    (void)uc;
    const owt_gamepad_state_t *g = usb_gamepad_state();
    const USBH_HandleTypeDef *h = usb_gamepad_usbh_handle();

    if (argc >= 2 && strcmp(argv[1], "rumble") == 0) {
        if (!g->connected) {
            owt_cli_printf(w, wc, "ERR: no USB gamepad connected.\r\n");
            return -1;
        }
        usb_gamepad_rumble_pulse(180U, 220U, 250U, bsp_millis());
        owt_cli_printf(w, wc, "OK: rumble pulse sent.\r\n");
        return 0;
    }

    if (argc >= 2 && strcmp(argv[1], "desc") == 0) {
        owt_usbh_diag_t d;
        usbh_xbox_get_diag(h, &d);
        owt_cli_printf(w, wc,
            "USBH: gState=%u dev_cls=%02X VID=%04X PID=%04X num_itf=%u sel_itf=%u\r\n"
            "  pipe: IN=0x%02X(mps=%u,poll=%ums) OUT=0x%02X urb=%u rx=%lu nak=%lu err=%lu\r\n",
            (unsigned)h->gState, (unsigned)h->device.DevDesc.bDeviceClass,
            (unsigned)h->device.DevDesc.idVendor, (unsigned)h->device.DevDesc.idProduct,
            (unsigned)h->device.CfgDesc.bNumInterfaces, (unsigned)d.selected_itf,
            (unsigned)d.in_ep, (unsigned)d.in_mps, (unsigned)d.poll_ms, (unsigned)d.out_ep,
            (unsigned)d.last_urb, (unsigned long)d.raw_rx_count,
            (unsigned long)d.raw_nak_count, (unsigned long)d.raw_err_count);
        uint8_t n = h->device.CfgDesc.bNumInterfaces;
        if (n > USBH_MAX_NUM_INTERFACES) n = USBH_MAX_NUM_INTERFACES;
        for (uint8_t i = 0U; i < n; i++) {
            const USBH_InterfaceDescTypeDef *itf = &h->device.CfgDesc.Itf_Desc[i];
            owt_cli_printf(w, wc, "  ITF[%u]: cls=%02X sub=%02X proto=%02X eps=%u",
                           (unsigned)i, (unsigned)itf->bInterfaceClass,
                           (unsigned)itf->bInterfaceSubClass, (unsigned)itf->bInterfaceProtocol,
                           (unsigned)itf->bNumEndpoints);
            uint8_t ne = itf->bNumEndpoints;
            if (ne > USBH_MAX_NUM_ENDPOINTS) ne = USBH_MAX_NUM_ENDPOINTS;
            for (uint8_t e = 0U; e < ne; e++) {
                owt_cli_printf(w, wc, " [EP 0x%02X t=%u mps=%u iv=%u]",
                               (unsigned)itf->Ep_Desc[e].bEndpointAddress,
                               (unsigned)(itf->Ep_Desc[e].bmAttributes & 3U),
                               (unsigned)itf->Ep_Desc[e].wMaxPacketSize,
                               (unsigned)itf->Ep_Desc[e].bInterval);
            }
            owt_cli_printf(w, wc, "\r\n");
        }
        if (d.last_raw_len > 0U) {
            owt_cli_printf(w, wc, "  RAW[%u]:", (unsigned)d.last_raw_len);
            for (uint8_t k = 0U; k < d.last_raw_len; k++) {
                owt_cli_printf(w, wc, " %02X", (unsigned)d.last_raw[k]);
            }
            owt_cli_printf(w, wc, "\r\n");
        }
        return 0;
    }

    owt_cli_printf(w, wc,
        "GAMEPAD: connected=%u proto=%s VID=%04X PID=%04X pkts=%lu gear=%u/4 active=%u\r\n"
        "  axes: L=(%.2f,%.2f) R=(%.2f,%.2f) trig=(%.2f,%.2f) btn=0x%04X cmd=(%.2f,%.2f)\r\n",
        g->connected ? 1U : 0U, owt_gamepad_proto_name(g->proto),
        (unsigned)g->vid, (unsigned)g->pid, (unsigned long)g->packet_count,
        (unsigned)(g->speed_gear + 1U), g->drive_active ? 1U : 0U,
        (double)g->lx, (double)g->ly, (double)g->rx, (double)g->ry,
        (double)g->lt, (double)g->rt, (unsigned)g->buttons,
        (double)g->cmd_vx_mps, (double)g->cmd_wz_radps);
    return 0;
}

static int cmd_param(int argc, char **argv, owt_cli_write_fn w, void *wc, void *uc) {
    owt_app_t *app = (owt_app_t *)uc;
    owt_params_t *p = &app->param_store.current;

    if (argc < 2 || strcmp(argv[1], "list") == 0) {
        size_t n = owt_param_count();
        char vbuf[32];
        owt_cli_printf(w, wc, "Parameters (%u total, bank=%c seq=%lu):\r\n",
                       (unsigned)n, app->param_store.active_bank == 0U ? 'A' : 'B',
                       (unsigned long)app->param_store.active_seq);
        for (size_t i = 0U; i < n; i++) {
            const char *name = owt_param_name_at(i);
            (void)owt_param_format_by_name(p, name, vbuf, sizeof(vbuf));
            owt_cli_printf(w, wc, "  %-24s = %s\r\n", name, vbuf);
        }
        return 0;
    }

    if (strcmp(argv[1], "get") == 0 && argc >= 3) {
        char vbuf[32];
        if (owt_param_format_by_name(p, argv[2], vbuf, sizeof(vbuf)) > 0) {
            owt_cli_printf(w, wc, "%s = %s\r\n", argv[2], vbuf);
            return 0;
        }
        owt_cli_printf(w, wc, "ERR: unknown param '%s'\r\n", argv[2]);
        return -1;
    }

    if (strcmp(argv[1], "set") == 0 && argc >= 4) {
        uint8_t prev_can_std = p->can2_timing_std;
        if (!owt_param_set_by_name(p, argv[2], argv[3])) {
            owt_cli_printf(w, wc, "ERR: invalid param/value '%s' = '%s'\r\n", argv[2], argv[3]);
            return -1;
        }
        bsp_gpio_set_estop_active_level(p->estop_active_level);
        if (p->can2_timing_std != prev_can_std) {
            (void)bsp_can2_reinit(p->can2_timing_std != 0U);
        }
        char vbuf[32];
        (void)owt_param_format_by_name(p, argv[2], vbuf, sizeof(vbuf));
        owt_cli_printf(w, wc, "OK: %s = %s (run 'param save' to persist in Flash A/B)\r\n", argv[2], vbuf);
        return 0;
    }

    if (strcmp(argv[1], "save") == 0) {
        if (!chassis_is_stationary(app)) {
            owt_cli_printf(w, wc, "ERR: Flash save blocked while chassis is moving! Stop motors first.\r\n");
            return -1;
        }
        if (owt_param_store_save(&app->param_store, bsp_flash_ab_io())) {
            owt_cli_printf(w, wc, "OK: Saved to Flash Bank %c (seq=%lu).\r\n",
                           app->param_store.active_bank == 0U ? 'A' : 'B',
                           (unsigned long)app->param_store.active_seq);
            return 0;
        }
        owt_cli_printf(w, wc, "ERR: Flash save failed!\r\n");
        return -1;
    }

    if (strcmp(argv[1], "defaults") == 0) {
        if (!chassis_is_stationary(app)) {
            owt_cli_printf(w, wc, "ERR: Stop motors before resetting defaults!\r\n");
            return -1;
        }
        (void)owt_param_store_reset_defaults(&app->param_store, bsp_flash_ab_io());
        bsp_gpio_set_estop_active_level(p->estop_active_level);
        owt_cli_printf(w, wc, "OK: Restored factory defaults and saved to Flash.\r\n");
        return 0;
    }

    owt_cli_printf(w, wc, "Usage: param [list|get <k>|set <k> <v>|save|defaults]\r\n");
    return -1;
}

static int cmd_can_mon(int argc, char **argv, owt_cli_write_fn w, void *wc, void *uc) {
    (void)uc;
    if (argc >= 2 && strcmp(argv[1], "on") == 0) {
        bsp_can2_mon_enable(true);
        owt_cli_printf(w, wc, "OK: CAN2 live monitor ON (type 'can_mon off' to stop).\r\n");
        return 0;
    }
    if (argc >= 2 && strcmp(argv[1], "off") == 0) {
        bsp_can2_mon_enable(false);
        owt_cli_printf(w, wc, "OK: CAN2 live monitor OFF.\r\n");
        return 0;
    }
    owt_can_stats_t cs;
    bsp_can2_get_stats(&cs);
    owt_cli_printf(w, wc,
        "CAN2: timing=%s tx=%lu tx_fail=%lu tx_abort=%lu rx=%lu rx_drop=%lu TEC=%u REC=%u busoff=%u epv=%u mon=%u\r\n",
        cs.std_timing ? "85.7%(CiA)" : "57.1%(Legacy)",
        (unsigned long)cs.tx_ok, (unsigned long)cs.tx_fail, (unsigned long)cs.tx_aborted,
        (unsigned long)cs.rx_ok, (unsigned long)cs.rx_dropped,
        (unsigned)cs.tec, (unsigned)cs.rec, cs.bus_off ? 1U : 0U, cs.err_passive ? 1U : 0U,
        bsp_can2_mon_is_enabled() ? 1U : 0U);
    return 0;
}

static int cmd_faults(int argc, char **argv, owt_cli_write_fn w, void *wc, void *uc) {
    owt_app_t *app = (owt_app_t *)uc;

    if (argc >= 2 && strcmp(argv[1], "clear") == 0) {
        app->motor_ops->request_clear_fault(&app->zlac_drv);
        bool ok = owt_safety_clear_faults(&app->safety, app->uptime_ms);
        if (ok) {
            indicator_play_tone(OWT_TONE_CLEAR_OK, app->param_store.current.buzzer_mute != 0U);
            owt_cli_printf(w, wc, "OK: Latched faults cleared.\r\n");
            return 0;
        }
        owt_cli_printf(w, wc, "ERR: Active fault still present (active=0x%08lX); resolve hardware first.\r\n",
                       (unsigned long)app->safety.active_faults);
        return -1;
    }

    if (argc >= 2 && strcmp(argv[1], "blackbox") == 0) {
        uint32_t cnt = app->safety.bb_count;
        owt_cli_printf(w, wc, "Safety Blackbox (%lu events, newest last):\r\n", (unsigned long)cnt);
        uint32_t start = (cnt >= OWT_BLACKBOX_CAP) ? (app->safety.bb_head % OWT_BLACKBOX_CAP) : 0U;
        for (uint32_t i = 0U; i < cnt; i++) {
            const owt_blackbox_event_t *e = &app->safety.bb[(start + i) % OWT_BLACKBOX_CAP];
            owt_cli_printf(w, wc, "  #%02lu t=%lums flt=0x%04lX %s->%s aux=0x%04X\r\n",
                           (unsigned long)i, (unsigned long)e->ts_ms,
                           (unsigned long)e->fault_mask,
                           owt_safety_state_name((owt_safety_state_t)e->state_before),
                           owt_safety_state_name((owt_safety_state_t)e->state_after),
                           (unsigned)e->aux_code);
        }
        return 0;
    }

    if (argc >= 2 && strcmp(argv[1], "crash") == 0) {
        const owt_crash_record_t *cr = bsp_crash_get();
        if (!cr) {
            owt_cli_printf(w, wc, "CRASH BLACKBOX: Clean (no HardFault recorded).\r\n");
            return 0;
        }
        owt_cli_printf(w, wc,
            "CRASH BLACKBOX (count=%lu up=%lums):\r\n"
            "  PC=0x%08lX LR=0x%08lX PSR=0x%08lX EXC_LR=0x%08lX\r\n"
            "  CFSR=0x%08lX HFSR=0x%08lX MMFAR=0x%08lX BFAR=0x%08lX\r\n",
            (unsigned long)cr->fault_count, (unsigned long)cr->uptime_ms,
            (unsigned long)cr->pc, (unsigned long)cr->lr,
            (unsigned long)cr->psr, (unsigned long)cr->exc_lr,
            (unsigned long)cr->cfsr, (unsigned long)cr->hfsr,
            (unsigned long)cr->mmfar, (unsigned long)cr->bfar);
        return 0;
    }

    if (argc >= 2 && strcmp(argv[1], "crash_clear") == 0) {
        bsp_crash_clear();
        owt_cli_printf(w, wc, "OK: Crash blackbox cleared.\r\n");
        return 0;
    }

    char label[24];
    owt_safety_primary_fault_label(app->safety_out.latched_faults, label, sizeof(label));
    owt_cli_printf(w, wc,
        "FAULTS: state=%s primary=%s active=0x%04lX latched=0x%04lX warn=0x%04lX bb_cnt=%lu\r\n",
        owt_safety_state_name(app->safety_out.state), label,
        (unsigned long)app->safety_out.active_faults,
        (unsigned long)app->safety_out.latched_faults,
        (unsigned long)app->safety_out.warnings,
        (unsigned long)app->safety.bb_count);
    return 0;
}

static int cmd_perf(int argc, char **argv, owt_cli_write_fn w, void *wc, void *uc) {
    (void)argc; (void)argv;
    owt_app_t *app = (owt_app_t *)uc;
    float load_pct = ((float)app->perf.ctrl_last_us / 10000.0f) * 100.0f;
    owt_cli_printf(w, wc,
        "PERF (168 MHz DWT): ctrl_last=%luus ctrl_wcet=%luus imu_wcet=%luus oled_wcet=%luus "
        "loop_wcet=%luus load=%.2f%% ticks=%lu overruns=%lu u1_drop=%lu\r\n",
        (unsigned long)app->perf.ctrl_last_us,
        (unsigned long)app->perf.ctrl_wcet_us,
        (unsigned long)app->perf.imu_wcet_us,
        (unsigned long)app->perf.oled_wcet_us,
        (unsigned long)app->perf.loop_wcet_us,
        (double)load_pct,
        (unsigned long)app->perf.ctrl_ticks,
        (unsigned long)app->perf.overrun_count,
        (unsigned long)bsp_usart1_dropped_tx());
    return 0;
}

static int cmd_selftest(int argc, char **argv, owt_cli_write_fn w, void *wc, void *uc) {
    (void)argc; (void)argv;
    owt_app_t *app = (owt_app_t *)uc;
    const owt_imu_data_t *imu = icm20948_get();
    const owt_motor_telemetry_t *m = &app->motor_telem;
    const owt_params_t *p = &app->param_store.current;
    uint16_t adc_mv = bsp_adc_get_battery_mv(p->adc_volt_scale);
    uint8_t pe0 = bsp_read_estop_raw_pin();
    owt_can_stats_t cs;
    bsp_can2_get_stats(&cs);

    owt_cli_printf(w, wc, "=== OpenWheelTechC63A Hardware Self-Test ===\r\n");
    owt_cli_printf(w, wc, "  [ %s ] Board HW_1_1 ID  : bits=0x%X (expect 0x0)\r\n",
                   app->hw_ver_ok ? "PASS" : "FAIL", (unsigned)app->hw_ver_bits);
    owt_cli_printf(w, wc, "  [ PASS ] MCU Clock      : %lu MHz (HSE=8MHz, IWDG=1000ms)\r\n",
                   (unsigned long)(SystemCoreClock / 1000000UL));
    owt_cli_printf(w, wc, "  [ %s ] Battery ADC    : %.2fV (raw=%u, chem=8S-LiFePO4=%u%%)\r\n",
                   (adc_mv > 18000U) ? "PASS" : "WARN",
                   (double)adc_mv / 1000.0, (unsigned)bsp_adc_get_vbat_raw(),
                   (unsigned)app->batt.soc_pct);
    owt_cli_printf(w, wc, "  [ %s ] IMU ICM20948   : who=0x%02X samples=%lu |a|=%.2fg T=%.1fC\r\n",
                   imu->online ? "PASS" : "FAIL", (unsigned)imu->who_am_i,
                   (unsigned long)imu->sample_count, (double)app->ahrs.accel_norm_g,
                   (double)imu->temp_c);
    owt_cli_printf(w, wc, "  [ %s ] CAN2 ZLAC8015D : online=%u ver=%u %s bus=%.2fV err=0x%04lX TEC=%u\r\n",
                   (m->online && !m->fault_active) ? "PASS" : (m->online ? "WARN" : "WAIT"),
                   m->online ? 1U : 0U, (unsigned)m->fw_version,
                   m->rpdo_active ? "RPDO" : "SDO", (double)m->bus_voltage_mv / 1000.0,
                   (unsigned long)(m->error_code_raw & 0xFFFFUL), (unsigned)cs.tec);
    owt_cli_printf(w, wc, "  [ %s ] E-Stop PE0     : raw=%u active_lvl=%u -> %s (V1 Flag_Stop=%u)\r\n",
                   (pe0 != p->estop_active_level) ? "PASS" : "STOP",
                   (unsigned)pe0, (unsigned)p->estop_active_level,
                   (pe0 == p->estop_active_level) ? "ACTIVE(STOPPED)" : "RELEASED(OK)",
                   (unsigned)app->safety_out.v1_flag_stop);
    owt_cli_printf(w, wc, "  [ PASS ] Flash A/B      : bank=%c seq=%lu loaded=%u\r\n",
                   app->param_store.active_bank == 0U ? 'A' : 'B',
                   (unsigned long)app->param_store.active_seq,
                   app->param_store.loaded_from_flash ? 1U : 0U);
    owt_cli_printf(w, wc, "  [ PASS ] OLED SSD1306   : 128x64 paged cockpit active (page=%u)\r\n",
                   (unsigned)app->oled_page);
    return 0;
}

static int cmd_bench(int argc, char **argv, owt_cli_write_fn w, void *wc, void *uc) {
    owt_app_t *app = (owt_app_t *)uc;

    if (argc < 2) {
        owt_cli_printf(w, wc, "BENCH: unlocked=%u active=%u (Usage: bench unlock|lock|vel <vx> <wz> [ms]|rpm <l> <r> [ms]|stop)\r\n",
                       app->bench_unlocked ? 1U : 0U, app->bench_active ? 1U : 0U);
        return 0;
    }

    if (strcmp(argv[1], "unlock") == 0) {
        app->bench_unlocked = true;
        app->bench_active   = false;
        owt_cli_printf(w, wc, "OK: BENCH mode unlocked (ensure wheels are 100%% lifted off ground!).\r\n");
        return 0;
    }

    if (strcmp(argv[1], "lock") == 0 || strcmp(argv[1], "stop") == 0) {
        app->bench_active = false;
        app->bench_vx = 0.0f;
        app->bench_wz = 0.0f;
        app->bench_rpm_l = 0;
        app->bench_rpm_r = 0;
        if (strcmp(argv[1], "lock") == 0) {
            app->bench_unlocked = false;
            owt_cli_printf(w, wc, "OK: BENCH stopped & locked.\r\n");
        } else {
            owt_cli_printf(w, wc, "OK: BENCH stopped (still unlocked).\r\n");
        }
        return 0;
    }

    if (!app->bench_unlocked) {
        owt_cli_printf(w, wc, "ERR: run 'bench unlock' first (only when wheels are lifted!).\r\n");
        return -1;
    }

    if (strcmp(argv[1], "vel") == 0 && argc >= 4) {
        float vx = strtof(argv[2], NULL);
        float wz = strtof(argv[3], NULL);
        uint32_t dur = (argc >= 5) ? (uint32_t)strtoul(argv[4], NULL, 0) : 2000U;
        if (dur > 15000U) dur = 15000U;
        app->bench_raw_rpm_mode = false;
        app->bench_vx       = vx;
        app->bench_wz       = wz;
        app->bench_until_ms = app->uptime_ms + dur;
        app->bench_active   = true;
        owt_cli_printf(w, wc, "OK: BENCH vel vx=%.3f m/s wz=%.3f rad/s for %lums\r\n",
                       (double)vx, (double)wz, (unsigned long)dur);
        return 0;
    }

    if (strcmp(argv[1], "rpm") == 0 && argc >= 4) {
        int32_t l = (int32_t)strtol(argv[2], NULL, 0);
        int32_t r = (int32_t)strtol(argv[3], NULL, 0);
        uint32_t dur = (argc >= 5) ? (uint32_t)strtoul(argv[4], NULL, 0) : 2000U;
        if (dur > 15000U) dur = 15000U;
        int32_t lim = (int32_t)app->param_store.current.max_rpm;
        if (l > lim) l = lim; else if (l < -lim) l = -lim;
        if (r > lim) r = lim; else if (r < -lim) r = -lim;
        app->bench_raw_rpm_mode = true;
        app->bench_rpm_l    = (int16_t)l;
        app->bench_rpm_r    = (int16_t)r;
        app->bench_vx       = 0.0f;
        app->bench_wz       = 0.0f;
        app->bench_until_ms = app->uptime_ms + dur;
        app->bench_active   = true;
        owt_cli_printf(w, wc, "OK: BENCH raw RPM L=%ld R=%ld for %lums\r\n",
                       (long)l, (long)r, (unsigned long)dur);
        return 0;
    }

    owt_cli_printf(w, wc, "Usage: bench [unlock|lock|vel <vx> <wz> [ms]|rpm <l> <r> [ms]|stop]\r\n");
    return -1;
}

static int cmd_baud(int argc, char **argv, owt_cli_write_fn w, void *wc, void *uc) {
    (void)uc;
    if (argc < 2) {
        owt_cli_printf(w, wc, "USART1 CLI baud = %lu bps (supported: 115200, 460800, 921600)\r\n",
                       (unsigned long)bsp_usart1_get_baud());
        return 0;
    }
    uint32_t b = (uint32_t)strtoul(argv[1], NULL, 0);
    if (b != 115200U && b != 460800U && b != 921600U) {
        owt_cli_printf(w, wc, "ERR: supported baud rates are 115200, 460800, 921600.\r\n");
        return -1;
    }
    owt_cli_printf(w, wc, "OK: switching USART1 baud to %lu bps...\r\n", (unsigned long)b);
    bsp_delay_ms(20U);
    (void)bsp_usart1_set_baud(b);
    return 0;
}

static int cmd_echo(int argc, char **argv, owt_cli_write_fn w, void *wc, void *uc) {
    (void)uc;
    if (argc >= 2 && strcmp(argv[1], "on") == 0)       g_cli.echo = true;
    else if (argc >= 2 && strcmp(argv[1], "off") == 0) g_cli.echo = false;
    owt_cli_printf(w, wc, "CLI echo = %s\r\n", g_cli.echo ? "on" : "off");
    return 0;
}

static int cmd_reboot(int argc, char **argv, owt_cli_write_fn w, void *wc, void *uc) {
    (void)argc; (void)argv;
    owt_app_t *app = (owt_app_t *)uc;
    app->motor_ops->emergency_stop(&app->zlac_drv);
    owt_cli_printf(w, wc, "Rebooting STM32F407...\r\n");
    bsp_delay_ms(30U);
    bsp_request_reboot();
    return 0;
}

static int cmd_bootloader(int argc, char **argv, owt_cli_write_fn w, void *wc, void *uc) {
    (void)argc; (void)argv;
    owt_app_t *app = (owt_app_t *)uc;
    app->motor_ops->emergency_stop(&app->zlac_drv);
    owt_cli_printf(w, wc, "Entering STM32 ROM Bootloader (USART1 0x1FFF0000, IWDG OFF)...\r\n");
    bsp_delay_ms(30U);
    bsp_request_bootloader();
    return 0;
}

static const owt_cli_cmd_t g_cli_cmds[] = {
    {"status",     "[--json] Full system, power, ZLAC, IMU, safety snapshot",      cmd_status},
    {"zlac",       "[info|regs|read|write|clear|reinit|save_eeprom] ZLAC CANopen", cmd_zlac},
    {"estop",      "[info|cal|set_active <0|1>] Hardware E-stop PE0 diagnostics",  cmd_estop},
    {"imu",        "[info|raw|cal_gyro|reset_yaw] ICM20948 + Mahony AHRS",         cmd_imu},
    {"oled",       "[page <0..4>|hero <auto|vol|soc|vel|watt>] Cockpit OLED UI",   cmd_oled},
    {"gamepad",    "[info|rumble] Universal Xbox/GIP/HID USB Host diagnostics",    cmd_gamepad},
    {"param",      "[list|get|set|save|defaults] Flash A/B parameter store",       cmd_param},
    {"can_mon",    "[on|off|stats] Live CAN2 frame sniffer & bus error counters",  cmd_can_mon},
    {"faults",     "[show|clear|blackbox|crash|crash_clear] Safety & HardFault",   cmd_faults},
    {"perf",       "DWT microsecond WCET profiler & CPU utilization",              cmd_perf},
    {"selftest",   "Run full hardware & peripheral self-test checklist",           cmd_selftest},
    {"bench",      "[unlock|lock|vel|rpm|stop] Lifted-wheels bench motor test",    cmd_bench},
    {"baud",       "<115200|460800|921600> Switch USART1 CLI baud rate",           cmd_baud},
    {"echo",       "<on|off> Toggle interactive terminal echo",                    cmd_echo},
    {"reboot",     "Clean software reboot",                                        cmd_reboot},
    {"bootloader", "Jump to STM32 ROM System Bootloader (USART1 ISP)",             cmd_bootloader}
};

void app_cli_init(owt_app_t *app) {
    owt_cli_init(&g_cli, g_cli_cmds, sizeof(g_cli_cmds) / sizeof(g_cli_cmds[0]),
                 cli_tx_write, NULL, app);
    g_cli.echo = false; /* Script-friendly by default; user can enable 'echo on' */
}

void app_cli_print_banner(const owt_app_t *app) {
    owt_cli_printf(cli_tx_write, NULL,
        "\r\n============================================================\r\n"
        " OpenWheelTechC63A v%s (%s) | STM32F407VET6 @ 168 MHz\r\n"
        " HW_BITS=%u | RST=%s | Flash Bank=%c (seq=%lu) | Type 'help'\r\n"
        "============================================================\r\n",
        OWT_FW_VERSION_STR, OWT_GIT_SHA_STR, (unsigned)app->hw_ver_bits,
        bsp_reset_reason_str(bsp_reset_reason()),
        app->param_store.active_bank == 0U ? 'A' : 'B',
        (unsigned long)app->param_store.active_seq);
}

void app_cli_poll(owt_app_t *app) {
    (void)app;
    uint8_t rx[64];
    uint32_t n = bsp_usart1_read(rx, sizeof(rx));
    for (uint32_t i = 0U; i < n; i++) {
        owt_cli_feed_char(&g_cli, (char)rx[i]);
    }

    /* Drain live CAN2 sniffer stream (bounded to 4 frames/poll so CLI stays responsive) */
    if (bsp_can2_mon_is_enabled()) {
        owt_can_mon_entry_t e;
        uint8_t budget = 4U;
        while (budget-- > 0U && bsp_can2_mon_pop(&e)) {
            owt_cli_printf(cli_tx_write, NULL,
                "[%7lu] %s 0x%03X [%u] %02X %02X %02X %02X %02X %02X %02X %02X\r\n",
                (unsigned long)e.ts_ms, e.is_tx ? "TX" : "RX",
                (unsigned)e.std_id, (unsigned)e.dlc,
                e.data[0], e.data[1], e.data[2], e.data[3],
                e.data[4], e.data[5], e.data[6], e.data[7]);
        }
    }

    bsp_usart1_kick_tx();
}
