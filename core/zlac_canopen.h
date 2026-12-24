#ifndef OWT_ZLAC_CANOPEN_H
#define OWT_ZLAC_CANOPEN_H

#include <stdint.h>
#include <stdbool.h>
#include "motor_driver.h"
#include "param_store.h"

typedef struct {
    uint16_t std_id;
    uint8_t  dlc;
    uint8_t  data[8];
} owt_can_frame_t;

typedef bool (*owt_can_tx_fn)(const owt_can_frame_t *frame, void *ctx);

typedef enum {
    ZLAC_FSM_OFFLINE = 0,
    ZLAC_FSM_PROBE_VER,
    ZLAC_FSM_VERIFY_PARAMS,
    ZLAC_FSM_CONFIG_PDO,
    ZLAC_FSM_ENABLE_SEQ,
    ZLAC_FSM_READY_DISABLED,
    ZLAC_FSM_OPERATIONAL,
    ZLAC_FSM_CLEAR_FAULT_SEQ,
    ZLAC_FSM_FAULT
} owt_zlac_fsm_state_t;

typedef struct {
    uint8_t  node_id;
    owt_can_tx_fn tx_fn;
    void *tx_ctx;

    owt_zlac_fsm_state_t fsm;
    uint8_t  substep;
    uint32_t last_probe_ms;
    uint32_t last_rx_ms;
    uint32_t last_hb_tx_ms;
    uint32_t last_diag_ms;
    uint32_t last_cmd_tx_ms;
    uint32_t sdo_sent_ms;
    bool     sdo_pending;
    uint16_t sdo_expect_idx;
    uint8_t  sdo_expect_sub;
    uint8_t  sdo_is_write;
    uint32_t sdo_last_val;
    bool     sdo_got_reply;
    bool     sdo_got_abort;
    uint32_t sdo_abort_code;

    /* Feature capability probes (Class B registers: abort-safe auto-degrade) */
    bool     cap_rpdo0_ok;
    bool     cap_cur_6077_ok;
    bool     cap_enc_6064_ok;
    bool     cap_temp_2032_ok;
    bool     cap_wd_1016_ok;
    uint8_t  diag_slot;
    uint8_t  enc_seen_mask; /* bit0=L(0x6064:01), bit1=R(0x6064:02); valid only when == 0x03 */
    bool     parking_engaged;
    uint32_t idle_since_ms;
    bool     pending_reinit;
    bool     pending_clear_fault;
    bool     pending_save_eeprom;

    /* Verified readback registers for CLI `zlac regs` */
    uint16_t reg_max_rpm;
    uint16_t reg_rated_cur;
    uint16_t reg_max_cur;
    uint16_t reg_poles;
    uint16_t reg_encoder;
    uint16_t reg_speed_kp;
    uint16_t reg_speed_ki;
    uint16_t reg_cur_kp;
    uint16_t reg_cur_ki;

    owt_motor_telemetry_t telem;
} owt_zlac_t;

void owt_zlac_init(owt_zlac_t *z, uint8_t node_id, owt_can_tx_fn tx_fn, void *tx_ctx);
void owt_zlac_on_can_rx(owt_zlac_t *z, const owt_can_frame_t *f, uint32_t now_ms);
void owt_zlac_tick(owt_zlac_t *z, const owt_params_t *p, uint32_t now_ms,
                   bool allow_enable, int16_t target_l_rpm, int16_t target_r_rpm);
void owt_zlac_estop_now(owt_zlac_t *z);
void owt_zlac_request_reinit(owt_zlac_t *z);
void owt_zlac_request_clear_fault(owt_zlac_t *z);
void owt_zlac_request_save_eeprom(owt_zlac_t *z);

/* Pure helper: build exact 0x60FF:03 packed velocity payload */
uint32_t owt_zlac_pack_rpm(int16_t left_rpm, int16_t right_rpm);

/* Pure helper: build SDO read/write CAN frames */
void owt_zlac_build_sdo_read(owt_can_frame_t *f, uint8_t node_id, uint16_t idx, uint8_t sub);
void owt_zlac_build_sdo_write(owt_can_frame_t *f, uint8_t node_id, uint16_t idx, uint8_t sub,
                              uint8_t nbytes, uint32_t val);

/* Decode ZLAC 0x603F error bitmask into human-readable short string */
void owt_zlac_error_to_str(uint16_t err16, char *out, size_t out_sz);

#endif /* OWT_ZLAC_CANOPEN_H */
