#include "usb_gamepad_host.h"
#include "usbh_xbox_universal.h"
#include "bsp_clock_time.h"

static USBH_HandleTypeDef  g_usbh_fs;
static owt_gamepad_state_t g_pad;
static bool     g_rumble_active = false;
static uint32_t g_rumble_stop_ms = 0U;

static void on_usb_user_event(USBH_HandleTypeDef *phost, uint8_t id) {
    (void)phost;
    if (id == HOST_USER_DISCONNECTION || id == HOST_USER_UNRECOVERED_ERROR) {
        owt_gamepad_on_disconnect(&g_pad);
        g_rumble_active = false;
    }
}

static void on_pad_conn(bool connected, owt_pad_proto_t proto, uint16_t vid, uint16_t pid) {
    if (connected) {
        g_pad.connected = true;
        g_pad.proto     = proto;
        g_pad.vid       = vid;
        g_pad.pid       = pid;
        g_pad.last_rx_ms = bsp_millis();
        g_rumble_active = false;
    } else {
        owt_gamepad_on_disconnect(&g_pad);
        g_rumble_active = false;
    }
}

static void on_pad_rx(owt_pad_proto_t proto, uint16_t vid, uint16_t pid,
                      const uint8_t *data, size_t len) {
    uint32_t now_ms = bsp_millis();
    g_pad.vid = vid;
    g_pad.pid = pid;
    switch (proto) {
        case OWT_PAD_XINPUT_WIRED:
            (void)owt_gamepad_decode_xinput(&g_pad, data, len, now_ms);
            break;
        case OWT_PAD_XINPUT_WIRELESS:
            (void)owt_gamepad_decode_xinput_wireless(&g_pad, data, len, now_ms);
            break;
        case OWT_PAD_XBOX_ONE_GIP:
            (void)owt_gamepad_decode_gip(&g_pad, data, len, now_ms);
            break;
        case OWT_PAD_HID_GENERIC:
            (void)owt_gamepad_decode_hid_generic(&g_pad, data, len, now_ms);
            break;
        default:
            break;
    }
}

void usb_gamepad_init(void) {
    owt_gamepad_init(&g_pad);
    usbh_xbox_set_callbacks(on_pad_rx, on_pad_conn);

    USBH_Init(&g_usbh_fs, on_usb_user_event, HOST_FS);
    USBH_RegisterClass(&g_usbh_fs, &USBH_XBOX_UNIVERSAL_CLASS);
    USBH_RegisterClass(&g_usbh_fs, &USBH_HID_GAMEPAD_CLASS);
    USBH_Start(&g_usbh_fs);
}

void usb_gamepad_rumble_pulse(uint8_t left_mag, uint8_t right_mag, uint16_t dur_ms, uint32_t now_ms) {
    if (!g_pad.connected) return;
    usbh_xbox_send_rumble(&g_usbh_fs, left_mag, right_mag);
    g_rumble_active  = true;
    g_rumble_stop_ms = now_ms + dur_ms;
}

void usb_gamepad_poll_fast(void) {
    USBH_Process(&g_usbh_fs);
}

void usb_gamepad_tick_100hz(const owt_params_t *p, uint32_t now_ms) {
    USBH_Process(&g_usbh_fs);
    owt_gamepad_compute_cmd(&g_pad, p, now_ms);

    if (g_rumble_active && (int32_t)(now_ms - g_rumble_stop_ms) >= 0) {
        g_rumble_active = false;
        usbh_xbox_send_rumble(&g_usbh_fs, 0U, 0U);
    }
}

owt_gamepad_state_t *usb_gamepad_state(void) {
    return &g_pad;
}

const USBH_HandleTypeDef *usb_gamepad_usbh_handle(void) {
    return &g_usbh_fs;
}
