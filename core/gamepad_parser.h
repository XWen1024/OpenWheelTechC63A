#ifndef OWT_GAMEPAD_PARSER_H
#define OWT_GAMEPAD_PARSER_H

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>
#include "param_store.h"

typedef enum {
    OWT_PAD_NONE = 0,
    OWT_PAD_XINPUT_WIRED,     /* Standard Xbox 360 & 99% XInput pads (Class FF/5D/01) */
    OWT_PAD_XINPUT_WIRELESS,  /* Xbox 360 2.4G receiver (Class FF/5D/81) */
    OWT_PAD_XBOX_ONE_GIP,     /* Xbox One / Series X|S GIP USB (Class FF/47/D0) */
    OWT_PAD_HID_GENERIC       /* Generic USB HID DInput / PS-style gamepad (Class 03) */
} owt_pad_proto_t;

/* Normalized digital button bitmask */
#define OWT_BTN_DPAD_UP    (1U << 0)
#define OWT_BTN_DPAD_DOWN  (1U << 1)
#define OWT_BTN_DPAD_LEFT  (1U << 2)
#define OWT_BTN_DPAD_RIGHT (1U << 3)
#define OWT_BTN_START      (1U << 4)
#define OWT_BTN_BACK       (1U << 5)
#define OWT_BTN_LS         (1U << 6)
#define OWT_BTN_RS         (1U << 7)
#define OWT_BTN_LB         (1U << 8)
#define OWT_BTN_RB         (1U << 9)
#define OWT_BTN_GUIDE      (1U << 10)
#define OWT_BTN_A          (1U << 12)
#define OWT_BTN_B          (1U << 13)
#define OWT_BTN_X          (1U << 14)
#define OWT_BTN_Y          (1U << 15)

typedef struct {
    bool            connected;
    owt_pad_proto_t proto;
    uint16_t        vid;
    uint16_t        pid;
    uint32_t        last_rx_ms;
    uint32_t        packet_count;

    /* Normalized axes in [-1.0, +1.0], triggers in [0.0, 1.0] */
    float           lx, ly;
    float           rx, ry;
    float           lt, rt;
    uint16_t        buttons;
    uint16_t        prev_buttons;

    /* Speed gear 0..3 (25%, 50%, 75%, 100% of gamepad_max_vx/wz) */
    uint8_t         speed_gear;

    /* Computed drive command & UI edges */
    bool            drive_active;
    bool            turbo_active;      /* LT + RT pulled -> 100% full speed */
    bool            prev_turbo_active;
    bool            turbo_entered_edge;
    float           cmd_vx_mps;
    float           cmd_wz_radps;
    int8_t          oled_page_delta;   /* -1, 0, +1 single-tick edge */
    bool            clear_fault_edge;  /* START+B */
    bool            gear_changed_edge;
} owt_gamepad_state_t;

void owt_gamepad_init(owt_gamepad_state_t *g);
void owt_gamepad_on_disconnect(owt_gamepad_state_t *g);

/* Decode raw USB interrupt-IN report by protocol */
bool owt_gamepad_decode_xinput(owt_gamepad_state_t *g, const uint8_t *buf, size_t len, uint32_t now_ms);
bool owt_gamepad_decode_xinput_wireless(owt_gamepad_state_t *g, const uint8_t *buf, size_t len, uint32_t now_ms);
bool owt_gamepad_decode_gip(owt_gamepad_state_t *g, const uint8_t *buf, size_t len, uint32_t now_ms);
bool owt_gamepad_decode_hid_generic(owt_gamepad_state_t *g, const uint8_t *buf, size_t len, uint32_t now_ms);

/* Compute smooth velocity command, deadman gate, speed gear & UI edges (call at 100 Hz) */
void owt_gamepad_compute_cmd(owt_gamepad_state_t *g, const owt_params_t *p, uint32_t now_ms);

const char *owt_gamepad_proto_name(owt_pad_proto_t proto);

#endif /* OWT_GAMEPAD_PARSER_H */
