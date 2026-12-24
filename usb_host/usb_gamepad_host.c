#include "usb_gamepad_host.h"
#include "usbh_xbox_universal.h"
#include "bsp_clock_time.h"
#include <math.h>

static USBH_HandleTypeDef  g_usbh_fs;
static owt_gamepad_state_t g_pad;

/* One-shot pulse rumble (highest priority: E-stop, impact thump, Turbo kick, gear click) */
static bool     g_pulse_active  = false;
static uint8_t  g_pulse_l       = 0U;
static uint8_t  g_pulse_r       = 0U;
static uint32_t g_pulse_stop_ms = 0U;

/* Anti-stuck-rumble output limiter (20 Hz max + guaranteed double STOP packet!) */
static uint8_t  g_sent_l        = 0U;
static uint8_t  g_sent_r        = 0U;
static uint8_t  g_stop_repeats  = 0U;
static uint32_t g_last_tx_ms    = 0U;
static uint32_t g_last_bump_ms  = 0U;

static void on_usb_user_event(USBH_HandleTypeDef *phost, uint8_t id) {
    (void)phost;
    if (id == HOST_USER_DISCONNECTION || id == HOST_USER_UNRECOVERED_ERROR) {
        owt_gamepad_on_disconnect(&g_pad);
        g_pulse_active = false;
        g_sent_l = g_sent_r = 0U;
        g_stop_repeats = 0U;
    }
}

static void on_pad_conn(bool connected, owt_pad_proto_t proto, uint16_t vid, uint16_t pid) {
    if (connected) {
        g_pad.connected  = true;
        g_pad.proto      = proto;
        g_pad.vid        = vid;
        g_pad.pid        = pid;
        g_pad.last_rx_ms = bsp_millis();
        g_pulse_active   = false;
        g_sent_l = g_sent_r = 0U;
        g_stop_repeats   = 0U;
    } else {
        owt_gamepad_on_disconnect(&g_pad);
        g_pulse_active = false;
        g_sent_l = g_sent_r = 0U;
        g_stop_repeats = 0U;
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

void usb_gamepad_poll_fast(void) {
    USBH_Process(&g_usbh_fs);
}

void usb_gamepad_rumble_pulse(uint8_t left_mag, uint8_t right_mag, uint16_t dur_ms, uint32_t now_ms) {
    if (!g_pad.connected) return;
    g_pulse_l       = left_mag;
    g_pulse_r       = right_mag;
    g_pulse_stop_ms = now_ms + dur_ms;
    g_pulse_active  = (left_mag > 0U || right_mag > 0U);
    if (!g_pulse_active) {
        g_stop_repeats = 2U;
    }
}

void usb_gamepad_tick_100hz(const owt_params_t *p, uint32_t now_ms) {
    USBH_Process(&g_usbh_fs);

    /* Ironclad disconnect E-stop guard: if USB link drops out of HOST_CLASS, zero immediately! */
    if (g_pad.connected && g_usbh_fs.gState != HOST_CLASS) {
        owt_gamepad_on_disconnect(&g_pad);
        g_pulse_active = false;
        g_sent_l = g_sent_r = 0U;
        g_stop_repeats = 0U;
    }

    owt_gamepad_compute_cmd(&g_pad, p, now_ms);
}

/* Fun, clean, non-annoying IMU + motion tactile haptics (strictly silent at rest!) */
void usb_gamepad_update_haptics(uint32_t now_ms, float imu_accel_g, float imu_tilt_deg,
                                float actual_vx_mps, bool driving_gamepad, bool turbo_active) {
    if (!g_pad.connected || g_usbh_fs.gState != HOST_CLASS) return;

    /* 1. IMU Impact / Bump / Chassis Tap Detection (|a| deviation from 1.0g > 0.28g) */
    float shock_g = fabsf(imu_accel_g - 1.0f);
    if (shock_g > 0.28f && (now_ms - g_last_bump_ms) >= 180U) {
        g_last_bump_ms = now_ms;
        float norm = (shock_g - 0.28f) / 0.80f;
        if (norm > 1.0f) norm = 1.0f;
        uint8_t bass = (uint8_t)(110.0f + norm * 145.0f);
        uint8_t buzz = (uint8_t)(70.0f + norm * 120.0f);
        usb_gamepad_rumble_pulse(bass, buzz, 100U, now_ms);
    }

    /* 2. Expire one-shot pulse cleanly */
    if (g_pulse_active && (int32_t)(now_ms - g_pulse_stop_ms) >= 0) {
        g_pulse_active = false;
        g_pulse_l = 0U;
        g_pulse_r = 0U;
    }

    /* 3. Compute desired continuous rumble (ONLY during active events, strictly 0 at rest!) */
    uint8_t want_l = 0U;
    uint8_t want_r = 0U;

    if (g_pulse_active) {
        want_l = g_pulse_l;
        want_r = g_pulse_r;
    } else if (imu_tilt_deg > 12.0f) {
        /* Steep slope / tilt warning: crisp right-motor buzz proportional to tilt 12..35 deg */
        float t = (imu_tilt_deg - 12.0f) / 23.0f;
        if (t > 1.0f) t = 1.0f;
        want_r = (uint8_t)(85.0f + t * 140.0f);
    } else if (driving_gamepad && turbo_active && fabsf(actual_vx_mps) > 0.20f) {
        /* Subtle Turbo engine purr while blasting at Turbo speed */
        float sp = fabsf(actual_vx_mps) / 1.50f;
        if (sp > 1.0f) sp = 1.0f;
        want_l = (uint8_t)(45.0f + sp * 65.0f);
        want_r = (uint8_t)(30.0f + sp * 45.0f);
    }

    /* 4. Rate-limited TX (<= 20 Hz) + guaranteed double (0,0) STOP packet so motors NEVER stick! */
    if ((now_ms - g_last_tx_ms) < 50U) return;

    bool changed = (want_l != g_sent_l || want_r != g_sent_r);
    if (changed) {
        usbh_xbox_send_rumble(&g_usbh_fs, want_l, want_r);
        g_sent_l = want_l;
        g_sent_r = want_r;
        g_last_tx_ms = now_ms;
        g_stop_repeats = (want_l == 0U && want_r == 0U) ? 1U : 0U;
    } else if (want_l == 0U && want_r == 0U && g_stop_repeats > 0U) {
        /* Send 1 redundant zero-rumble packet 50 ms later in case wireless 2.4G dropped the first */
        usbh_xbox_send_rumble(&g_usbh_fs, 0U, 0U);
        g_stop_repeats--;
        g_last_tx_ms = now_ms;
    }
}

owt_gamepad_state_t *usb_gamepad_state(void) {
    return &g_pad;
}

const USBH_HandleTypeDef *usb_gamepad_usbh_handle(void) {
    return &g_usbh_fs;
}
