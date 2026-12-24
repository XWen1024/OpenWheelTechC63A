#include "zlac_canopen.h"
#include <string.h>
#include <stdio.h>

#define ZLAC_SDO_TIMEOUT_MS     40U
#define ZLAC_HB_TIMEOUT_MS      1500U   /* Drive sends heartbeat every 500 ms -> 3x safety margin! */
#define ZLAC_PROBE_INTERVAL_MS  500U

static uint32_t get_le32(const uint8_t *d) {
    return ((uint32_t)d[0]) | ((uint32_t)d[1] << 8) | ((uint32_t)d[2] << 16) | ((uint32_t)d[3] << 24);
}

static int32_t get_le_i32(const uint8_t *d) {
    return (int32_t)get_le32(d);
}

uint32_t owt_zlac_pack_rpm(int16_t left_rpm, int16_t right_rpm) {
    return ((uint32_t)(uint16_t)right_rpm << 16) | (uint32_t)(uint16_t)left_rpm;
}

void owt_zlac_build_sdo_read(owt_can_frame_t *f, uint8_t node_id, uint16_t idx, uint8_t sub) {
    f->std_id = (uint16_t)(0x600U + node_id);
    f->dlc    = 8U;
    f->data[0] = 0x40U;
    f->data[1] = (uint8_t)(idx & 0xFFU);
    f->data[2] = (uint8_t)((idx >> 8) & 0xFFU);
    f->data[3] = sub;
    f->data[4] = 0U; f->data[5] = 0U; f->data[6] = 0U; f->data[7] = 0U;
}

void owt_zlac_build_sdo_write(owt_can_frame_t *f, uint8_t node_id, uint16_t idx, uint8_t sub,
                              uint8_t nbytes, uint32_t val) {
    f->std_id = (uint16_t)(0x600U + node_id);
    f->dlc    = 8U;
    f->data[0] = (nbytes == 1U) ? 0x2FU : ((nbytes == 2U) ? 0x2BU : 0x23U);
    f->data[1] = (uint8_t)(idx & 0xFFU);
    f->data[2] = (uint8_t)((idx >> 8) & 0xFFU);
    f->data[3] = sub;
    f->data[4] = (uint8_t)(val & 0xFFU);
    f->data[5] = (uint8_t)((val >> 8) & 0xFFU);
    f->data[6] = (uint8_t)((val >> 16) & 0xFFU);
    f->data[7] = (uint8_t)((val >> 24) & 0xFFU);
}

static bool send_frame(owt_zlac_t *z, const owt_can_frame_t *f) {
    if (!z->tx_fn) return false;
    bool ok = z->tx_fn(f, z->tx_ctx);
    if (ok) z->telem.tx_count++;
    return ok;
}

static void send_nmt(owt_zlac_t *z, uint8_t cmd, uint8_t target_node) {
    owt_can_frame_t f = {0};
    f.std_id = 0x000U;
    f.dlc = 2U;
    f.data[0] = cmd;
    f.data[1] = target_node;
    (void)send_frame(z, &f);
}

static void start_sdo_read(owt_zlac_t *z, uint16_t idx, uint8_t sub, uint32_t now_ms) {
    owt_can_frame_t f;
    owt_zlac_build_sdo_read(&f, z->node_id, idx, sub);
    /* Arm pending state BEFORE TX so fast ISR or synchronous mock replies are never missed */
    z->sdo_pending = true;
    z->sdo_expect_idx = idx;
    z->sdo_expect_sub = sub;
    z->sdo_is_write = 0U;
    z->sdo_got_reply = false;
    z->sdo_got_abort = false;
    z->sdo_sent_ms = now_ms;
    if (!send_frame(z, &f)) {
        z->sdo_pending = false;
    }
}

static void start_sdo_write(owt_zlac_t *z, uint16_t idx, uint8_t sub, uint8_t nbytes,
                            uint32_t val, uint32_t now_ms) {
    owt_can_frame_t f;
    owt_zlac_build_sdo_write(&f, z->node_id, idx, sub, nbytes, val);
    /* Arm pending state BEFORE TX so fast ISR or synchronous mock replies are never missed */
    z->sdo_pending = true;
    z->sdo_expect_idx = idx;
    z->sdo_expect_sub = sub;
    z->sdo_is_write = 1U;
    z->sdo_got_reply = false;
    z->sdo_got_abort = false;
    z->sdo_sent_ms = now_ms;
    if (!send_frame(z, &f)) {
        z->sdo_pending = false;
    }
}

static void send_velocity_fast(owt_zlac_t *z, int16_t l_rpm, int16_t r_rpm) {
    uint32_t packed = owt_zlac_pack_rpm(l_rpm, r_rpm);
    owt_can_frame_t f = {0};
    if (z->cap_rpdo0_ok) {
        /* Sub-millisecond RPDO0 (0x200 + NodeID): 4-byte packed 0x60FF:03, zero SDO roundtrip */
        f.std_id = (uint16_t)(0x200U + z->node_id);
        f.dlc = 4U;
        f.data[0] = (uint8_t)(packed & 0xFFU);
        f.data[1] = (uint8_t)((packed >> 8) & 0xFFU);
        f.data[2] = (uint8_t)((packed >> 16) & 0xFFU);
        f.data[3] = (uint8_t)((packed >> 24) & 0xFFU);
    } else {
        /* Seamless non-blocking async SDO write fallback (verified live on ver 25603) */
        owt_zlac_build_sdo_write(&f, z->node_id, 0x60FFU, 3U, 4U, packed);
    }
    (void)send_frame(z, &f);
}

void owt_zlac_init(owt_zlac_t *z, uint8_t node_id, owt_can_tx_fn tx_fn, void *tx_ctx) {
    memset(z, 0, sizeof(*z));
    z->node_id = node_id;
    z->tx_fn   = tx_fn;
    z->tx_ctx  = tx_ctx;
    z->fsm     = ZLAC_FSM_OFFLINE;
    /* Optimistically probe Class B capabilities on first connect; auto-degrade on SDO Abort */
    z->cap_cur_6077_ok  = true;
    z->cap_enc_6064_ok  = true;
    z->cap_temp_2032_ok = true;
    z->cap_wd_1016_ok   = true;
}

static void mark_offline(owt_zlac_t *z) {
    z->fsm = ZLAC_FSM_OFFLINE;
    z->substep = 0U;
    z->sdo_pending = false;
    z->telem.online = false;
    z->telem.ready = false;
    z->telem.enabled = false;
    /* Fix legacy D-14: immediately zero cached velocity feedback on disconnect! */
    z->telem.act_vel_l_01rpm = 0;
    z->telem.act_vel_r_01rpm = 0;
    z->telem.enc_pos_valid = false;
    z->enc_seen_mask = 0U;
    z->telem.phase_cur_l_a = 0.0f;
    z->telem.phase_cur_r_a = 0.0f;
    z->telem.bus_voltage_mv = 0U;
}

void owt_zlac_on_can_rx(owt_zlac_t *z, const owt_can_frame_t *f, uint32_t now_ms) {
    if (!z || !f) return;
    z->telem.rx_count++;

    /* 1. Heartbeat / Bootup (0x700 + node_id) */
    if (f->std_id == (uint16_t)(0x700U + z->node_id)) {
        z->last_rx_ms = now_ms;
        z->telem.online = true;
        if (f->dlc >= 1U && f->data[0] == 0x00U) {
            /* Drive just rebooted (e.g., 26V power cycled) -> force full re-init! */
            z->pending_reinit = true;
        }
        return;
    }

    /* 2. TPDO0 Velocity Feedback (0x190 + node_id - 1) */
    if (f->std_id == (uint16_t)(0x190U + z->node_id - 1U) && f->dlc == 8U) {
        z->last_rx_ms = now_ms;
        z->telem.online = true;
        z->telem.act_vel_l_01rpm = get_le_i32(&f->data[0]);
        z->telem.act_vel_r_01rpm = get_le_i32(&f->data[4]);
        return;
    }

    /* 3. TPDO1 Encoder Position Feedback (0x280 + node_id) */
    if (f->std_id == (uint16_t)(0x280U + z->node_id) && f->dlc == 8U) {
        z->last_rx_ms = now_ms;
        z->telem.enc_pos_l = get_le_i32(&f->data[0]);
        z->telem.enc_pos_r = get_le_i32(&f->data[4]);
        z->telem.enc_pos_valid = true;
        return;
    }

    /* 4. TSDO Response (0x580 + node_id) */
    if (f->std_id == (uint16_t)(0x580U + z->node_id) && f->dlc == 8U) {
        z->last_rx_ms = now_ms;
        z->telem.online = true;
        uint8_t  cmd = f->data[0];
        uint16_t idx = (uint16_t)f->data[1] | ((uint16_t)f->data[2] << 8);
        uint8_t  sub = f->data[3];
        uint32_t val = get_le32(&f->data[4]);

        /* Ignore unsolicited ACKs to fire-and-forget 0x60FF:03 writes */
        if (idx == 0x60FFU && sub == 3U && cmd == 0x60U &&
            (!z->sdo_pending || z->sdo_expect_idx != 0x60FFU)) {
            return;
        }

        if (z->sdo_pending && idx == z->sdo_expect_idx && sub == z->sdo_expect_sub) {
            z->sdo_pending = false;
            if (cmd == 0x80U) {
                z->sdo_got_abort = true;
                z->sdo_abort_code = val;
                z->telem.sdo_abort_count++;
            } else {
                z->sdo_got_reply = true;
                z->sdo_last_val = val;
            }
        }
    }
}

static bool poll_sdo_done(owt_zlac_t *z, uint32_t now_ms, bool *timed_out) {
    *timed_out = false;
    if (!z->sdo_pending) return true;
    if ((now_ms - z->sdo_sent_ms) >= ZLAC_SDO_TIMEOUT_MS) {
        z->sdo_pending = false;
        *timed_out = true;
        return true;
    }
    return false;
}

static void parse_statusword(owt_zlac_t *z, uint32_t sw) {
    z->telem.statusword_raw = sw;
    uint16_t l = (uint16_t)(sw & 0xFFFFU);
    uint16_t r = (uint16_t)((sw >> 16) & 0xFFFFU);
    z->telem.enabled        = ((l & 0x07U) == 0x07U) && ((r & 0x07U) == 0x07U);
    /* CiA-402 standard: bit 3 (0x08) = Fault, bit 7 (0x80) = Warning */
    z->telem.fault_active   = ((l & 0x08U) != 0U) || ((r & 0x08U) != 0U);
    z->telem.warning_active = ((l & 0x80U) != 0U) || ((r & 0x80U) != 0U);
}

void owt_zlac_tick(owt_zlac_t *z, const owt_params_t *p, uint32_t now_ms,
                   bool allow_enable, int16_t target_l_rpm, int16_t target_r_rpm) {
    if (!z || !p) return;

    if (z->pending_reinit) {
        z->pending_reinit = false;
        mark_offline(z);
    }

    /* Heartbeat / RX watchdog (fixes legacy D-02 forever: 500ms HB vs 1500ms timeout) */
    if (z->fsm != ZLAC_FSM_OFFLINE && z->fsm != ZLAC_FSM_PROBE_VER) {
        if ((now_ms - z->last_rx_ms) > ZLAC_HB_TIMEOUT_MS) {
            mark_offline(z);
            return;
        }
    }

    /* Master heartbeat broadcast (for ZLAC 0x1016 consumer watchdog if supported) */
    if (z->fsm >= ZLAC_FSM_READY_DISABLED && z->cap_wd_1016_ok) {
        if ((now_ms - z->last_hb_tx_ms) >= 100U) {
            z->last_hb_tx_ms = now_ms;
            owt_can_frame_t hb = {.std_id = 0x700U, .dlc = 1U, .data = {0x05U}};
            (void)send_frame(z, &hb);
        }
    }

    /* Explicit fault clear request */
    if (z->pending_clear_fault &&
        (z->fsm == ZLAC_FSM_FAULT || z->fsm == ZLAC_FSM_READY_DISABLED || z->fsm == ZLAC_FSM_OPERATIONAL)) {
        z->pending_clear_fault = false;
        z->fsm = ZLAC_FSM_CLEAR_FAULT_SEQ;
        z->substep = 0U;
        z->sdo_pending = false;
    }

    bool sdo_tmo = false;
    switch (z->fsm) {
        case ZLAC_FSM_OFFLINE:
            if ((now_ms - z->last_probe_ms) >= ZLAC_PROBE_INTERVAL_MS) {
                z->last_probe_ms = now_ms;
                send_nmt(z, 0x80U, z->node_id); /* Pre-Op */
                start_sdo_read(z, 0x2031U, 0U, now_ms);
                z->fsm = ZLAC_FSM_PROBE_VER;
            }
            break;

        case ZLAC_FSM_PROBE_VER:
            if (!poll_sdo_done(z, now_ms, &sdo_tmo)) break;
            if (!sdo_tmo && z->sdo_got_reply && !z->sdo_got_abort) {
                z->telem.fw_version = (uint16_t)(z->sdo_last_val & 0xFFFFU);
                z->telem.online = true;
                z->fsm = ZLAC_FSM_VERIFY_PARAMS;
                z->substep = 0U;
            } else {
                z->fsm = ZLAC_FSM_OFFLINE;
            }
            break;

        case ZLAC_FSM_VERIFY_PARAMS: {
            /* Non-blocking Read-Compare-Write sequence (NEVER auto-writes 0x2010 EEPROM!) */
            if (!poll_sdo_done(z, now_ms, &sdo_tmo)) break;
            if (sdo_tmo) { mark_offline(z); break; }

            /* Process reply from previous substep if any */
            switch (z->substep) {
                case 0: start_sdo_read(z, 0x200FU, 0U, now_ms); z->substep = 1; break;
                case 1:
                    if (z->sdo_got_reply && z->sdo_last_val != 1U) {
                        start_sdo_write(z, 0x200FU, 0U, 2U, 1U, now_ms); z->substep = 2;
                    } else {
                        start_sdo_read(z, 0x6060U, 0U, now_ms); z->substep = 3;
                    }
                    break;
                case 2: start_sdo_read(z, 0x6060U, 0U, now_ms); z->substep = 3; break;
                case 3:
                    if (z->sdo_got_reply && (z->sdo_last_val & 0xFFU) != 3U) {
                        start_sdo_write(z, 0x6060U, 0U, 1U, 3U, now_ms); z->substep = 4;
                    } else {
                        start_sdo_read(z, 0x2008U, 0U, now_ms); z->substep = 5;
                    }
                    break;
                case 4: start_sdo_read(z, 0x2008U, 0U, now_ms); z->substep = 5; break;
                case 5:
                    z->reg_max_rpm = (uint16_t)z->sdo_last_val;
                    if (z->sdo_got_reply && z->reg_max_rpm != p->max_rpm) {
                        start_sdo_write(z, 0x2008U, 0U, 2U, p->max_rpm, now_ms); z->substep = 6;
                    } else {
                        start_sdo_read(z, 0x2014U, 1U, now_ms); z->substep = 7;
                    }
                    break;
                case 6: z->reg_max_rpm = p->max_rpm; start_sdo_read(z, 0x2014U, 1U, now_ms); z->substep = 7; break;
                case 7:
                    z->reg_rated_cur = (uint16_t)z->sdo_last_val;
                    start_sdo_read(z, 0x2015U, 1U, now_ms); z->substep = 8;
                    break;
                case 8:
                    z->reg_max_cur = (uint16_t)z->sdo_last_val;
                    start_sdo_read(z, 0x200CU, 1U, now_ms); z->substep = 9;
                    break;
                case 9:
                    z->reg_poles = (uint16_t)z->sdo_last_val;
                    start_sdo_read(z, 0x200EU, 1U, now_ms); z->substep = 10;
                    break;
                case 10:
                    z->reg_encoder = (uint16_t)z->sdo_last_val;
                    start_sdo_read(z, 0x201DU, 1U, now_ms); z->substep = 11;
                    break;
                case 11:
                    z->reg_speed_kp = (uint16_t)z->sdo_last_val;
                    start_sdo_read(z, 0x201EU, 1U, now_ms); z->substep = 12;
                    break;
                case 12:
                    z->reg_speed_ki = (uint16_t)z->sdo_last_val;
                    start_sdo_read(z, 0x2019U, 1U, now_ms); z->substep = 13;
                    break;
                case 13:
                    z->reg_cur_kp = (uint16_t)z->sdo_last_val;
                    start_sdo_read(z, 0x201AU, 1U, now_ms); z->substep = 14;
                    break;
                case 14:
                    z->reg_cur_ki = (uint16_t)z->sdo_last_val;
                    /* Set heartbeat producer to 500 ms (RAM only, fixes D-02 5150ms > 5000ms bug!) */
                    start_sdo_write(z, 0x1017U, 0U, 2U, 500U, now_ms); z->substep = 15;
                    break;
                case 15:
                    /* Clear parking mode on startup */
                    start_sdo_write(z, 0x2026U, 4U, 2U, 0U, now_ms); z->substep = 16;
                    break;
                case 16:
                    /* Zero target velocity */
                    start_sdo_write(z, 0x60FFU, 3U, 4U, 0U, now_ms); z->substep = 17;
                    break;
                default:
                    z->fsm = ZLAC_FSM_CONFIG_PDO;
                    z->substep = 0U;
                    break;
            }
            break;
        }

        case ZLAC_FSM_CONFIG_PDO: {
            if (!poll_sdo_done(z, now_ms, &sdo_tmo)) break;
            if (sdo_tmo) { mark_offline(z); break; }

            switch (z->substep) {
                /* TPDO0 (0x190): 0x606C:01 + 0x606C:02 */
                case 0: start_sdo_write(z, 0x1A00U, 0U, 1U, 0U, now_ms); z->substep = 1; break;
                case 1: start_sdo_write(z, 0x1A00U, 1U, 4U, 0x606C0120UL, now_ms); z->substep = 2; break;
                case 2: start_sdo_write(z, 0x1A00U, 2U, 4U, 0x606C0220UL, now_ms); z->substep = 3; break;
                case 3: start_sdo_write(z, 0x1800U, 1U, 4U, (uint32_t)(0x190U + z->node_id - 1U), now_ms); z->substep = 4; break;
                case 4: start_sdo_write(z, 0x1800U, 2U, 1U, 254U, now_ms); z->substep = 5; break;
                case 5: start_sdo_write(z, 0x1800U, 3U, 2U, 100U, now_ms); z->substep = 6; break;
                case 6: start_sdo_write(z, 0x1800U, 5U, 2U, 20U, now_ms); z->substep = 7; break; /* event timer 20ms (abort-safe) */
                case 7: start_sdo_write(z, 0x1A00U, 0U, 1U, 2U, now_ms); z->substep = 8; break;

                /* Probe RPDO0 (0x200 + node_id) -> 0x60FF:03 if enabled in params */
                case 8:
                    if (!p->can2_use_rpdo) {
                        z->cap_rpdo0_ok = false;
                        z->substep = 15;
                    } else {
                        z->cap_rpdo0_ok = true;
                        start_sdo_write(z, 0x1400U, 1U, 4U, 0x80000200UL | z->node_id, now_ms);
                        z->substep = 9;
                    }
                    break;
                case 9:
                    if (z->sdo_got_abort) { z->cap_rpdo0_ok = false; z->substep = 15; break; }
                    start_sdo_write(z, 0x1600U, 0U, 1U, 0U, now_ms); z->substep = 10;
                    break;
                case 10:
                    if (z->sdo_got_abort) { z->cap_rpdo0_ok = false; z->substep = 15; break; }
                    start_sdo_write(z, 0x1600U, 1U, 4U, 0x60FF0320UL, now_ms); z->substep = 11;
                    break;
                case 11:
                    if (z->sdo_got_abort) { z->cap_rpdo0_ok = false; z->substep = 15; break; }
                    start_sdo_write(z, 0x1600U, 0U, 1U, 1U, now_ms); z->substep = 12;
                    break;
                case 12:
                    if (z->sdo_got_abort) { z->cap_rpdo0_ok = false; z->substep = 15; break; }
                    start_sdo_write(z, 0x1400U, 2U, 1U, 254U, now_ms); z->substep = 13;
                    break;
                case 13:
                    if (z->sdo_got_abort) { z->cap_rpdo0_ok = false; z->substep = 15; break; }
                    start_sdo_write(z, 0x1400U, 1U, 4U, 0x00000200UL | z->node_id, now_ms); z->substep = 14;
                    break;
                case 14:
                    if (z->sdo_got_abort) z->cap_rpdo0_ok = false;
                    z->substep = 15;
                    break;

                /* Probe drive-side consumer heartbeat watchdog 0x1016:01 (Node 0, 500ms) */
                case 15:
                    z->telem.rpdo_active = z->cap_rpdo0_ok;
                    start_sdo_write(z, 0x1016U, 1U, 4U, (0UL << 16) | 500UL, now_ms);
                    z->substep = 16;
                    break;
                case 16:
                    z->cap_wd_1016_ok = (!z->sdo_got_abort && z->sdo_got_reply);
                    z->telem.wd_active = z->cap_wd_1016_ok;
                    /* Start NMT Operational */
                    send_nmt(z, 0x01U, z->node_id);
                    z->telem.ready = true;
                    z->fsm = allow_enable ? ZLAC_FSM_ENABLE_SEQ : ZLAC_FSM_READY_DISABLED;
                    z->substep = 0U;
                    break;
                default:
                    z->fsm = ZLAC_FSM_READY_DISABLED;
                    break;
            }
            break;
        }

        case ZLAC_FSM_ENABLE_SEQ:
            if (!poll_sdo_done(z, now_ms, &sdo_tmo)) break;
            if (sdo_tmo) { mark_offline(z); break; }
            if (!allow_enable) {
                start_sdo_write(z, 0x6040U, 0U, 2U, 0x00U, now_ms);
                z->fsm = ZLAC_FSM_READY_DISABLED;
                z->substep = 0U;
                break;
            }
            switch (z->substep) {
                case 0: start_sdo_write(z, 0x6040U, 0U, 2U, 0x06U, now_ms); z->substep = 1; break;
                case 1: start_sdo_write(z, 0x6040U, 0U, 2U, 0x07U, now_ms); z->substep = 2; break;
                case 2: start_sdo_write(z, 0x6040U, 0U, 2U, 0x0FU, now_ms); z->substep = 3; break;
                default:
                    z->telem.enabled = true;
                    z->sdo_got_reply = false;
                    z->sdo_got_abort = false;
                    z->fsm = ZLAC_FSM_OPERATIONAL;
                    z->substep = 0U;
                    break;
            }
            break;

        case ZLAC_FSM_CLEAR_FAULT_SEQ:
            if (!poll_sdo_done(z, now_ms, &sdo_tmo)) break;
            if (sdo_tmo) { mark_offline(z); break; }
            switch (z->substep) {
                case 0: start_sdo_write(z, 0x6040U, 0U, 2U, 0x00U, now_ms); z->substep = 1; break;
                case 1: start_sdo_write(z, 0x6040U, 0U, 2U, 0x80U, now_ms); z->substep = 2; break;
                case 2: start_sdo_read(z, 0x6041U, 0U, now_ms); z->substep = 3; break;
                default:
                    if (z->sdo_got_reply) parse_statusword(z, z->sdo_last_val);
                    z->fsm = z->telem.fault_active ? ZLAC_FSM_FAULT : ZLAC_FSM_READY_DISABLED;
                    z->substep = 0U;
                    break;
            }
            break;

        case ZLAC_FSM_READY_DISABLED:
            if (allow_enable && !z->telem.fault_active) {
                z->fsm = ZLAC_FSM_ENABLE_SEQ;
                z->substep = 0U;
                break;
            }
            /* Handle explicit CLI EEPROM save while safely disabled */
            if (z->pending_save_eeprom && !z->sdo_pending) {
                z->pending_save_eeprom = false;
                start_sdo_write(z, 0x2010U, 0U, 2U, 1U, now_ms);
                break;
            }
            /* Fall through to diagnostic polling */
            goto diag_poll;

        case ZLAC_FSM_OPERATIONAL:
            if (!allow_enable) {
                send_velocity_fast(z, 0, 0);
                if (!z->sdo_pending) {
                    start_sdo_write(z, 0x6040U, 0U, 2U, 0x00U, now_ms);
                    z->telem.enabled = false;
                    z->fsm = ZLAC_FSM_READY_DISABLED;
                    z->substep = 0U;
                }
                break;
            }

            /* Optional parking mode toggle */
            if (target_l_rpm != 0 || target_r_rpm != 0) {
                z->idle_since_ms = now_ms;
                if (z->parking_engaged && !z->sdo_pending) {
                    z->parking_engaged = false;
                    start_sdo_write(z, 0x2026U, 4U, 2U, 0U, now_ms);
                }
            } else if (p->parking_mode_enable && !z->parking_engaged &&
                       (now_ms - z->idle_since_ms) > 10000U && !z->sdo_pending) {
                z->parking_engaged = true;
                start_sdo_write(z, 0x2026U, 4U, 2U, 1U, now_ms);
            }

            /* 100 Hz fast velocity command (RPDO0 or non-blocking async SDO 0x60FF:03) */
            if ((now_ms - z->last_cmd_tx_ms) >= 10U) {
                z->last_cmd_tx_ms = now_ms;
                send_velocity_fast(z, target_l_rpm, target_r_rpm);
            }
            goto diag_poll;

        case ZLAC_FSM_FAULT:
            send_velocity_fast(z, 0, 0);
            goto diag_poll;
    }
    return;

diag_poll:
    /* Consume any completed diagnostic SDO (including fast <1ms replies where sdo_pending is already cleared!) */
    if (z->sdo_pending || z->sdo_got_reply || z->sdo_got_abort) {
        if (!poll_sdo_done(z, now_ms, &sdo_tmo)) return;
        bool got_reply = z->sdo_got_reply;
        bool got_abort = z->sdo_got_abort;
        z->sdo_got_reply = false;
        z->sdo_got_abort = false;

        if (!sdo_tmo) {
            if (got_abort) {
                /* Auto-degrade optional Class B registers cleanly */
                if (z->sdo_expect_idx == 0x6077U) z->cap_cur_6077_ok = false;
                else if (z->sdo_expect_idx == 0x6064U) z->cap_enc_6064_ok = false;
                else if (z->sdo_expect_idx == 0x2032U) z->cap_temp_2032_ok = false;
            } else if (got_reply && !z->sdo_is_write) {
                switch (z->sdo_expect_idx) {
                    case 0x6041U:
                        parse_statusword(z, z->sdo_last_val);
                        if (z->telem.fault_active) {
                            z->fsm = ZLAC_FSM_FAULT;
                            start_sdo_read(z, 0x603FU, 0U, now_ms);
                            return;
                        } else {
                            z->telem.error_code_raw = 0U;
                        }
                        break;
                    case 0x603FU:
                        z->telem.error_code_raw = z->sdo_last_val;
                        break;
                    case 0x2035U:
                        z->telem.bus_voltage_mv = (uint16_t)(z->sdo_last_val * 10U); /* 0.01V -> mV */
                        break;
                    case 0x6077U:
                        z->telem.cur_valid = true;
                        if (z->sdo_expect_sub == 1U) {
                            z->telem.phase_cur_l_a = (float)(int16_t)(z->sdo_last_val & 0xFFFFU) * 0.1f;
                        } else if (z->sdo_expect_sub == 2U) {
                            z->telem.phase_cur_r_a = (float)(int16_t)(z->sdo_last_val & 0xFFFFU) * 0.1f;
                        }
                        break;
                    case 0x6064U:
                        if (z->sdo_expect_sub == 1U) {
                            z->telem.enc_pos_l = (int32_t)z->sdo_last_val;
                            z->enc_seen_mask |= 0x01U;
                        } else if (z->sdo_expect_sub == 2U) {
                            z->telem.enc_pos_r = (int32_t)z->sdo_last_val;
                            z->enc_seen_mask |= 0x02U;
                        }
                        if (z->enc_seen_mask == 0x03U) {
                            z->telem.enc_pos_valid = true;
                        }
                        break;
                    case 0x2032U:
                        z->telem.temp_valid = true;
                        z->telem.driver_temp_01c = (int16_t)(z->sdo_last_val & 0xFFFFU);
                        break;
                    default:
                        break;
                }
            }
        }
    }

    /* Schedule next round-robin diagnostic SDO read (every 50 ms -> full 7-slot sweep in 350 ms!) */
    if (!z->sdo_pending && (now_ms - z->last_diag_ms) >= 50U) {
        z->last_diag_ms = now_ms;
        for (int tries = 0; tries < 7; tries++) {
            uint8_t slot = z->diag_slot;
            z->diag_slot = (uint8_t)((z->diag_slot + 1U) % 7U);
            if (slot == 0U) { start_sdo_read(z, 0x6041U, 0U, now_ms); break; }
            if (slot == 1U) { start_sdo_read(z, 0x2035U, 0U, now_ms); break; }
            if (slot == 2U && z->cap_cur_6077_ok) { start_sdo_read(z, 0x6077U, 1U, now_ms); break; }
            if (slot == 3U && z->cap_cur_6077_ok) { start_sdo_read(z, 0x6077U, 2U, now_ms); break; }
            if (slot == 4U && z->cap_enc_6064_ok) { start_sdo_read(z, 0x6064U, 1U, now_ms); break; }
            if (slot == 5U && z->cap_enc_6064_ok) { start_sdo_read(z, 0x6064U, 2U, now_ms); break; }
            if (slot == 6U && z->cap_temp_2032_ok) { start_sdo_read(z, 0x2032U, 3U, now_ms); break; }
        }
    }
}

void owt_zlac_estop_now(owt_zlac_t *z) {
    if (!z) return;
    send_velocity_fast(z, 0, 0);
    owt_can_frame_t dis;
    owt_zlac_build_sdo_write(&dis, z->node_id, 0x6040U, 0U, 2U, 0x00U);
    (void)send_frame(z, &dis);
    z->telem.enabled = false;
    if (z->fsm == ZLAC_FSM_OPERATIONAL || z->fsm == ZLAC_FSM_ENABLE_SEQ) {
        z->fsm = ZLAC_FSM_READY_DISABLED;
    }
}

void owt_zlac_request_reinit(owt_zlac_t *z) {
    if (z) z->pending_reinit = true;
}

void owt_zlac_request_clear_fault(owt_zlac_t *z) {
    if (z) z->pending_clear_fault = true;
}

void owt_zlac_request_save_eeprom(owt_zlac_t *z) {
    if (z) z->pending_save_eeprom = true;
}

void owt_zlac_error_to_str(uint16_t err16, char *out, size_t out_sz) {
    if (!out || out_sz == 0U) return;
    if (err16 == 0U) { snprintf(out, out_sz, "NONE"); return; }
    if (err16 & (1U << 0))      snprintf(out, out_sz, "OVERVOLT");
    else if (err16 & (1U << 1)) snprintf(out, out_sz, "UNDERVOLT");
    else if (err16 & (1U << 2)) snprintf(out, out_sz, "OVERCUR");
    else if (err16 & (1U << 3)) snprintf(out, out_sz, "OVERLOAD");
    else if (err16 & (1U << 4)) snprintf(out, out_sz, "CUR_DIFF");
    else if (err16 & (1U << 5)) snprintf(out, out_sz, "ENC_DIFF");
    else if (err16 & (1U << 6)) snprintf(out, out_sz, "SPD_ERR");
    else if (err16 & (1U << 7)) snprintf(out, out_sz, "VREF_ERR");
    else if (err16 & (1U << 8)) snprintf(out, out_sz, "EEPROM_ERR");
    else if (err16 & (1U << 9)) snprintf(out, out_sz, "HALL_ERR");
    else if (err16 & (1U << 10))snprintf(out, out_sz, "OVERTEMP");
    else if (err16 & (1U << 11))snprintf(out, out_sz, "ENC_ERR");
    else snprintf(out, out_sz, "ERR_0x%04X", err16);
}
