#include "zlac8015d_drv.h"
#include "bsp_can.h"
#include "bsp_clock_time.h"
#include "bsp_watchdog_crash.h"

static bool can2_tx_adapter(const owt_can_frame_t *frame, void *ctx) {
    (void)ctx;
    return bsp_can2_send(frame);
}

static void zlac_ops_init(void *ctx, const owt_params_t *params) {
    (void)params;
    owt_zlac_drv_t *drv = (owt_zlac_drv_t *)ctx;
    owt_zlac_init(&drv->zlac, 1U, can2_tx_adapter, drv);
}

static void zlac_ops_tick(void *ctx, const owt_params_t *params, uint32_t now_ms,
                          bool allow_enable, int16_t target_l_rpm, int16_t target_r_rpm) {
    owt_zlac_drv_t *drv = (owt_zlac_drv_t *)ctx;
    bsp_can2_housekeep(now_ms);

    owt_can_frame_t f;
    while (bsp_can2_pop_rx(&f)) {
        owt_zlac_on_can_rx(&drv->zlac, &f, now_ms);
    }

    owt_zlac_tick(&drv->zlac, params, now_ms, allow_enable, target_l_rpm, target_r_rpm);
}

static void zlac_ops_estop(void *ctx) {
    owt_zlac_drv_t *drv = (owt_zlac_drv_t *)ctx;
    owt_zlac_estop_now(&drv->zlac);
}

static void zlac_ops_clear_fault(void *ctx) {
    owt_zlac_drv_t *drv = (owt_zlac_drv_t *)ctx;
    owt_zlac_request_clear_fault(&drv->zlac);
}

static void zlac_ops_reinit(void *ctx) {
    owt_zlac_drv_t *drv = (owt_zlac_drv_t *)ctx;
    owt_zlac_request_reinit(&drv->zlac);
}

static void zlac_ops_get_telem(const void *ctx, owt_motor_telemetry_t *out) {
    const owt_zlac_drv_t *drv = (const owt_zlac_drv_t *)ctx;
    if (out) {
        *out = drv->zlac.telem;
    }
}

static const owt_motor_ops_t g_zlac8015d_ops = {
    .name                = "ZLAC8015D_CANopen",
    .init                = zlac_ops_init,
    .tick                = zlac_ops_tick,
    .emergency_stop      = zlac_ops_estop,
    .request_clear_fault = zlac_ops_clear_fault,
    .request_reinit      = zlac_ops_reinit,
    .get_telemetry       = zlac_ops_get_telem
};

const owt_motor_ops_t *zlac8015d_get_ops(void) {
    return &g_zlac8015d_ops;
}

owt_zlac_t *zlac8015d_core(owt_zlac_drv_t *drv) {
    return &drv->zlac;
}

static bool cli_sdo_wait_reply(owt_zlac_drv_t *drv, uint16_t idx, uint8_t sub,
                               bool is_read, uint32_t *val_out, uint32_t *abort_out,
                               uint32_t timeout_ms) {
    uint32_t t0 = bsp_millis();
    uint16_t rx_cob = (uint16_t)(0x580U + drv->zlac.node_id);
    if (abort_out) *abort_out = 0U;

    while ((bsp_millis() - t0) < timeout_ms) {
        bsp_watchdog_feed();
        owt_can_frame_t f;
        while (bsp_can2_pop_rx(&f)) {
            uint32_t now_ms = bsp_millis();
            owt_zlac_on_can_rx(&drv->zlac, &f, now_ms);
            if (f.std_id == rx_cob && f.dlc >= 4U) {
                uint16_t r_idx = (uint16_t)((uint16_t)f.data[1] | ((uint16_t)f.data[2] << 8U));
                uint8_t  r_sub = f.data[3];
                if (r_idx == idx && r_sub == sub) {
                    uint8_t cmd = f.data[0];
                    if (cmd == 0x80U) {
                        if (abort_out) {
                            *abort_out = (uint32_t)f.data[4] |
                                         ((uint32_t)f.data[5] << 8U) |
                                         ((uint32_t)f.data[6] << 16U) |
                                         ((uint32_t)f.data[7] << 24U);
                        }
                        return false;
                    }
                    if (!is_read && cmd == 0x60U) {
                        return true;
                    }
                    if (is_read && (cmd & 0xE0U) == 0x40U) {
                        uint32_t v = (uint32_t)f.data[4] |
                                     ((uint32_t)f.data[5] << 8U) |
                                     ((uint32_t)f.data[6] << 16U) |
                                     ((uint32_t)f.data[7] << 24U);
                        if (val_out) *val_out = v;
                        return true;
                    }
                }
            }
        }
    }
    return false;
}

bool zlac8015d_cli_sdo_read(owt_zlac_drv_t *drv, uint16_t idx, uint8_t sub,
                            uint32_t *val_out, uint32_t *abort_out, uint32_t timeout_ms) {
    owt_can_frame_t req;
    owt_zlac_build_sdo_read(&req, drv->zlac.node_id, idx, sub);
    if (!bsp_can2_send(&req)) return false;
    return cli_sdo_wait_reply(drv, idx, sub, true, val_out, abort_out, timeout_ms);
}

bool zlac8015d_cli_sdo_write(owt_zlac_drv_t *drv, uint16_t idx, uint8_t sub,
                             uint8_t nbytes, uint32_t val,
                             uint32_t *abort_out, uint32_t timeout_ms) {
    owt_can_frame_t req;
    owt_zlac_build_sdo_write(&req, drv->zlac.node_id, idx, sub, nbytes, val);
    if (!bsp_can2_send(&req)) return false;
    return cli_sdo_wait_reply(drv, idx, sub, false, NULL, abort_out, timeout_ms);
}
