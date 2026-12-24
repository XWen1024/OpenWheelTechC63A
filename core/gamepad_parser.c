#include "gamepad_parser.h"
#include <string.h>
#include <math.h>

static int16_t get_le_i16(const uint8_t *b) {
    return (int16_t)((uint16_t)b[0] | ((uint16_t)b[1] << 8));
}

static uint16_t get_le_u16(const uint8_t *b) {
    return (uint16_t)((uint16_t)b[0] | ((uint16_t)b[1] << 8));
}

static float norm_i16(int16_t v) {
    if (v <= -32767) return -1.0f;
    return (float)v / 32767.0f;
}

static float shape_axis(float raw, float dz) {
    float a = fabsf(raw);
    if (a <= dz) return 0.0f;
    float s = (a - dz) / (1.0f - dz);
    /* Blend linear + cubic for ultra-smooth low-speed precision and crisp full deflection */
    float shaped = 0.55f * s + 0.45f * s * s * s;
    return (raw < 0.0f) ? -shaped : shaped;
}

void owt_gamepad_init(owt_gamepad_state_t *g) {
    memset(g, 0, sizeof(*g));
    g->speed_gear = 1U; /* Default 50% speed gear (safe) */
}

void owt_gamepad_on_disconnect(owt_gamepad_state_t *g) {
    if (!g) return;
    uint8_t gear = g->speed_gear;
    memset(g, 0, sizeof(*g));
    g->speed_gear = gear;
}

/* Standard XInput 20-byte report (0x00 0x14 <btn_lo> <btn_hi> <LT> <RT> <LX:2> <LY:2> <RX:2> <RY:2> ...) */
bool owt_gamepad_decode_xinput(owt_gamepad_state_t *g, const uint8_t *buf, size_t len, uint32_t now_ms) {
    if (!g || !buf || len < 14U) return false;
    if (buf[0] != 0x00U || buf[1] < 0x14U) return false;

    g->connected = true;
    g->proto = OWT_PAD_XINPUT_WIRED;
    g->last_rx_ms = now_ms;
    g->packet_count++;
    g->buttons = get_le_u16(&buf[2]);
    g->lt = (float)buf[4] / 255.0f;
    g->rt = (float)buf[5] / 255.0f;
    g->lx = norm_i16(get_le_i16(&buf[6]));
    g->ly = norm_i16(get_le_i16(&buf[8]));
    g->rx = norm_i16(get_le_i16(&buf[10]));
    g->ry = norm_i16(get_le_i16(&buf[12]));
    return true;
}

/* Xbox 360 Wireless 2.4G Receiver (29-byte packet; input reports have buf[0]==0x00 && buf[1]==0x01 && buf[5]==0x13) */
bool owt_gamepad_decode_xinput_wireless(owt_gamepad_state_t *g, const uint8_t *buf, size_t len, uint32_t now_ms) {
    if (!g || !buf || len < 18U) return false;
    /* Connection event packet: buf[0]==0x08 */
    if (buf[0] == 0x08U) {
        if ((buf[1] & 0x80U) == 0U) {
            owt_gamepad_on_disconnect(g);
        }
        return false;
    }
    if (buf[0] != 0x00U || (buf[1] & 0x01U) == 0U) return false;

    g->connected = true;
    g->proto = OWT_PAD_XINPUT_WIRELESS;
    g->last_rx_ms = now_ms;
    g->packet_count++;
    g->buttons = get_le_u16(&buf[6]);
    g->lt = (float)buf[8] / 255.0f;
    g->rt = (float)buf[9] / 255.0f;
    g->lx = norm_i16(get_le_i16(&buf[10]));
    g->ly = norm_i16(get_le_i16(&buf[12]));
    g->rx = norm_i16(get_le_i16(&buf[14]));
    g->ry = norm_i16(get_le_i16(&buf[16]));
    return true;
}

/* Xbox One / Series X|S GIP input report (0x20 <flags> <seq> <len> <btn0> <btn1> <LT:2> <RT:2> <LX:2> <LY:2> <RX:2> <RY:2>) */
bool owt_gamepad_decode_gip(owt_gamepad_state_t *g, const uint8_t *buf, size_t len, uint32_t now_ms) {
    if (!g || !buf || len < 18U) return false;
    if (buf[0] != 0x20U) return false;

    g->connected = true;
    g->proto = OWT_PAD_XBOX_ONE_GIP;
    g->last_rx_ms = now_ms;
    g->packet_count++;

    uint8_t b0 = buf[4];
    uint8_t b1 = buf[5];
    uint16_t btns = 0U;
    if (b0 & 0x04U) btns |= OWT_BTN_START;
    if (b0 & 0x08U) btns |= OWT_BTN_BACK;
    if (b0 & 0x10U) btns |= OWT_BTN_A;
    if (b0 & 0x20U) btns |= OWT_BTN_B;
    if (b0 & 0x40U) btns |= OWT_BTN_X;
    if (b0 & 0x80U) btns |= OWT_BTN_Y;
    if (b1 & 0x01U) btns |= OWT_BTN_DPAD_UP;
    if (b1 & 0x02U) btns |= OWT_BTN_DPAD_DOWN;
    if (b1 & 0x04U) btns |= OWT_BTN_DPAD_LEFT;
    if (b1 & 0x08U) btns |= OWT_BTN_DPAD_RIGHT;
    if (b1 & 0x10U) btns |= OWT_BTN_LB;
    if (b1 & 0x20U) btns |= OWT_BTN_RB;
    if (b1 & 0x40U) btns |= OWT_BTN_LS;
    if (b1 & 0x80U) btns |= OWT_BTN_RS;
    g->buttons = btns;

    uint16_t lt10 = get_le_u16(&buf[6]) & 0x03FFU;
    uint16_t rt10 = get_le_u16(&buf[8]) & 0x03FFU;
    g->lt = (float)lt10 / 1023.0f;
    g->rt = (float)rt10 / 1023.0f;
    g->lx = norm_i16(get_le_i16(&buf[10]));
    g->ly = norm_i16(get_le_i16(&buf[12]));
    g->rx = norm_i16(get_le_i16(&buf[14]));
    g->ry = norm_i16(get_le_i16(&buf[16]));
    return true;
}

/* Generic 8-byte DInput / PS-style USB HID gamepad fallback:
 * Byte 0..3 = LX, LY, RX, RY (0..255 centered at 128); Byte 5 low nibble = hat (0..7), high = A/B/X/Y; Byte 6 = LB/RB/LT/RT/BACK/START */
bool owt_gamepad_decode_hid_generic(owt_gamepad_state_t *g, const uint8_t *buf, size_t len, uint32_t now_ms) {
    if (!g || !buf || len < 7U) return false;
    g->connected = true;
    g->proto = OWT_PAD_HID_GENERIC;
    g->last_rx_ms = now_ms;
    g->packet_count++;

    g->lx = ((float)buf[0] - 127.5f) / 127.5f;
    g->ly = -(((float)buf[1] - 127.5f) / 127.5f); /* HID Y is inverted (0=up) */
    g->rx = ((float)buf[2] - 127.5f) / 127.5f;
    g->ry = -(((float)buf[3] - 127.5f) / 127.5f);

    uint16_t btns = 0U;
    uint8_t hat = buf[5] & 0x0FU;
    if (hat == 0U || hat == 1U || hat == 7U) btns |= OWT_BTN_DPAD_UP;
    if (hat == 3U || hat == 4U || hat == 5U) btns |= OWT_BTN_DPAD_DOWN;
    if (hat == 5U || hat == 6U || hat == 7U) btns |= OWT_BTN_DPAD_LEFT;
    if (hat == 1U || hat == 2U || hat == 3U) btns |= OWT_BTN_DPAD_RIGHT;
    if (buf[5] & 0x10U) btns |= OWT_BTN_Y;
    if (buf[5] & 0x20U) btns |= OWT_BTN_B;
    if (buf[5] & 0x40U) btns |= OWT_BTN_A;
    if (buf[5] & 0x80U) btns |= OWT_BTN_X;
    if (buf[6] & 0x01U) btns |= OWT_BTN_LB;
    if (buf[6] & 0x02U) btns |= OWT_BTN_RB;
    if (buf[6] & 0x10U) btns |= OWT_BTN_BACK;
    if (buf[6] & 0x20U) btns |= OWT_BTN_START;
    g->buttons = btns;
    g->lt = (buf[6] & 0x04U) ? 1.0f : 0.0f;
    g->rt = (buf[6] & 0x08U) ? 1.0f : 0.0f;
    return true;
}

void owt_gamepad_compute_cmd(owt_gamepad_state_t *g, const owt_params_t *p, uint32_t now_ms) {
    (void)now_ms;
    static const float k_gear_scale[4] = {0.25f, 0.50f, 0.75f, 1.00f};
    if (!g || !p) return;

    g->oled_page_delta = 0;
    g->clear_fault_edge = false;
    g->gear_changed_edge = false;
    g->turbo_entered_edge = false;

    if (!g->connected) {
        g->drive_active = false;
        g->turbo_active = false;
        g->prev_turbo_active = false;
        g->cmd_vx_mps = 0.0f;
        g->cmd_wz_radps = 0.0f;
        return;
    }

    /* NOTE: XInput / 2.4G gamepads are event-driven (report-on-change): holding a stick steady
     * at full deflection legitimately produces USB NAKs without new packets!
     * Disconnect E-stop is enforced by USB_OTG_FS hardware disconnect + HOST_CLASS link monitor
     * calling owt_gamepad_on_disconnect() immediately (<10 ms). */

    uint16_t rising = (uint16_t)(g->buttons & ~g->prev_buttons);
    g->prev_buttons = g->buttons;

    /* D-pad Left/Right flips OLED diagnostic pages */
    if (rising & OWT_BTN_DPAD_RIGHT) g->oled_page_delta = +1;
    else if (rising & OWT_BTN_DPAD_LEFT) g->oled_page_delta = -1;

    /* Speed gear paddle shifters: RB or D-pad Up = Gear UP; LB or D-pad Down = Gear DOWN */
    if ((rising & (OWT_BTN_RB | OWT_BTN_DPAD_UP)) && g->speed_gear < 3U) {
        g->speed_gear++;
        g->gear_changed_edge = true;
    } else if ((rising & (OWT_BTN_LB | OWT_BTN_DPAD_DOWN)) && g->speed_gear > 0U) {
        g->speed_gear--;
        g->gear_changed_edge = true;
    }

    /* START + B requests safe fault clear (never bypasses active E-stop) */
    if ((g->buttons & OWT_BTN_START) && (rising & OWT_BTN_B)) {
        g->clear_fault_edge = true;
    }

    /* LT + RT combo -> instant 100% Full-Speed Turbo (up to robot max_vx/max_wz!) */
    g->turbo_active = (g->lt > 0.50f) && (g->rt > 0.50f);
    if (g->turbo_active && !g->prev_turbo_active) {
        g->turbo_entered_edge = true;
    }
    g->prev_turbo_active = g->turbo_active;

    float vy_stick = shape_axis(g->ly, p->gamepad_deadzone);  /* Left stick Y -> Forward/Back */
    float wz_stick = shape_axis(-g->rx, p->gamepad_deadzone); /* Right stick X left -> +wz CCW */
    if (fabsf(wz_stick) < 1e-4f) {
        wz_stick = shape_axis(-g->lx, p->gamepad_deadzone);
    }

    bool stick_moved  = (fabsf(vy_stick) > 0.0f || fabsf(wz_stick) > 0.0f);
    bool deadman_held = (g->lt > 0.50f) || (g->rt > 0.50f) ||
                        ((g->buttons & (OWT_BTN_LB | OWT_BTN_RB)) != 0U);

    if (p->gamepad_deadman_req) {
        g->drive_active = deadman_held;
    } else {
        /* Direct stick drive: push stick = move, release stick = immediate stop */
        g->drive_active = stick_moved;
    }

    /* Pressing A acts as immediate soft brake */
    if (g->buttons & OWT_BTN_A) {
        g->cmd_vx_mps = 0.0f;
        g->cmd_wz_radps = 0.0f;
        return;
    }

    if (g->drive_active) {
        if (g->turbo_active) {
            /* 100% Full-Speed Turbo unlocks full chassis max_vx / max_wz! */
            g->cmd_vx_mps   = vy_stick * p->max_vx_mps;
            g->cmd_wz_radps = wz_stick * p->max_wz_radps;
        } else {
            float scale = k_gear_scale[g->speed_gear & 0x03U];
            g->cmd_vx_mps   = vy_stick * p->gamepad_max_vx_mps * scale;
            g->cmd_wz_radps = wz_stick * p->gamepad_max_wz_radps * scale;
        }
    } else {
        g->cmd_vx_mps = 0.0f;
        g->cmd_wz_radps = 0.0f;
    }
}

const char *owt_gamepad_proto_name(owt_pad_proto_t proto) {
    switch (proto) {
        case OWT_PAD_XINPUT_WIRED:    return "XINPUT";
        case OWT_PAD_XINPUT_WIRELESS: return "X360-2.4G";
        case OWT_PAD_XBOX_ONE_GIP:    return "XBOX-GIP";
        case OWT_PAD_HID_GENERIC:     return "HID-PAD";
        default:                      return "NONE";
    }
}
