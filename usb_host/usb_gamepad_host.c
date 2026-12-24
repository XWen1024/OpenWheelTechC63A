#include "usb_gamepad_host.h"
#include "usbh_xbox_universal.h"
#include "bsp_clock_time.h"
#include <math.h>

static USBH_HandleTypeDef  g_usbh_fs;
static owt_gamepad_state_t g_pad;

/* One-shot pulse rumble + crisp post-impact silence notch for unmistakable Weber contrast! */
static bool     g_pulse_active   = false;
static uint8_t  g_pulse_l        = 0U;
static uint8_t  g_pulse_r        = 0U;
static uint32_t g_pulse_stop_ms  = 0U;
static uint32_t g_notch_until_ms = 0U; /* Brief silence gap after bump so impact pops over Turbo purr */

/* 200 Hz high-pass IMU bump & threshold peak-hold detector */
static bool     g_imu_hp_init     = false;
static float    g_ax_lpf          = 0.0f;
static float    g_az_lpf          = 9.80665f;
static float    g_imu_shock_peak  = 0.0f;

/* Anti-stuck-rumble output limiter + guaranteed double STOP packet */
static uint8_t  g_sent_l          = 0U;
static uint8_t  g_sent_r          = 0U;
static uint8_t  g_stop_repeats    = 0U;
static uint32_t g_last_tx_ms      = 0U;
static uint32_t g_last_bump_ms    = 0U;

static void on_usb_user_event(USBH_HandleTypeDef *phost, uint8_t id) {
    (void)phost;
    if (id == HOST_USER_DISCONNECTION || id == HOST_USER_UNRECOVERED_ERROR) {
        owt_gamepad_on_disconnect(&g_pad);
        g_pulse_active = false;
        g_notch_until_ms = 0U;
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
        g_notch_until_ms = 0U;
        g_sent_l = g_sent_r = 0U;
        g_stop_repeats   = 0U;
    } else {
        owt_gamepad_on_disconnect(&g_pad);
        g_pulse_active = false;
        g_notch_until_ms = 0U;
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
    g_pulse_l        = left_mag;
    g_pulse_r        = right_mag;
    g_pulse_stop_ms  = now_ms + dur_ms;
    g_pulse_active   = (left_mag > 0U || right_mag > 0U);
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
        g_notch_until_ms = 0U;
        g_sent_l = g_sent_r = 0U;
        g_stop_repeats = 0U;
    }

    owt_gamepad_compute_cmd(&g_pad, p, now_ms);
}

/* 200 Hz high-pass shock + pitch-kick peak detector (captures sharp 10-25ms door thresholds!) */
void usb_gamepad_feed_imu_200hz(float ax_mps2, float az_mps2, float gy_rads) {
    if (!g_imu_hp_init) {
        g_ax_lpf = ax_mps2;
        g_az_lpf = az_mps2;
        g_imu_hp_init = true;
        return;
    }

    /* Fast EMA (~1.6 Hz cutoff @ 200 Hz) removes static gravity & steady slope cleanly */
    g_ax_lpf += 0.05f * (ax_mps2 - g_ax_lpf);
    g_az_lpf += 0.05f * (az_mps2 - g_az_lpf);

    float hp_az_g   = fabsf(az_mps2 - g_az_lpf) * (1.0f / 9.80665f);
    float hp_ax_g   = fabsf(ax_mps2 - g_ax_lpf) * (1.0f / 9.80665f);
    float pitch_kick = fabsf(gy_rads) * 0.16f; /* Crossing a curb/threshold rocks pitch! */

    /* Vertical Z-bounce + pitch kick dominate door thresholds; lower X-weight prevents false bumps on hard Turbo launch */
    float score = hp_az_g + 0.35f * hp_ax_g + pitch_kick;
    if (score > g_imu_shock_peak) {
        g_imu_shock_peak = score;
    }
}

/* High-contrast dual-channel IMU + motion haptics:
 *   - Turbo engine hum stays light on the RIGHT motor (R=30..65, L=16..28) -> feels sporty, never masks bumps!
 *   - Door thresholds / bumps SLAM the heavy LEFT bass hammer (L=210..255) + 55ms post-impact silence notch
 *     so every curb/threshold hits with unmistakable crisp contrast even during full Turbo! */
void usb_gamepad_update_haptics(uint32_t now_ms, float imu_accel_g, float imu_tilt_deg,
                                float actual_vx_mps, bool driving_gamepad, bool turbo_active) {
    (void)imu_accel_g;
    if (!g_pad.connected || g_usbh_fs.gState != HOST_CLASS) return;

    /* 1. Consume 200 Hz peak-held threshold/bump shock */
    float shock = g_imu_shock_peak;
    g_imu_shock_peak = 0.0f;

    /* Trigger crisp high-contrast bump slam (threshold 0.15g catches real door sills & chassis taps!) */
    bool triggered_urgent = false;
    if (shock > 0.15f && (now_ms - g_last_bump_ms) >= 160U) {
        g_last_bump_ms = now_ms;
        float norm = (shock - 0.15f) / 0.35f;
        if (norm > 1.0f) norm = 1.0f;

        uint8_t  bass   = (uint8_t)(205.0f + norm * 50.0f);  /* Heavy 205..255 bass slam! */
        uint8_t  buzz   = (uint8_t)(170.0f + norm * 85.0f);  /* Crisp transient snap */
        uint16_t dur_ms = (uint16_t)(95.0f + norm * 85.0f);  /* 95..180 ms */

        usb_gamepad_rumble_pulse(bass, buzz, dur_ms, now_ms);
        g_notch_until_ms = now_ms + dur_ms + 55U; /* 55ms crisp silence gap after slam for pop! */
        triggered_urgent = true;
    }

    /* 2. Expire one-shot pulse cleanly */
    if (g_pulse_active && (int32_t)(now_ms - g_pulse_stop_ms) >= 0) {
        g_pulse_active = false;
        g_pulse_l = 0U;
        g_pulse_r = 0U;
    }

    /* 3. Channel-separated continuous target */
    uint8_t want_l = 0U;
    uint8_t want_r = 0U;

    if (g_pulse_active) {
        want_l = g_pulse_l;
        want_r = g_pulse_r;
    } else if ((int32_t)(now_ms - g_notch_until_ms) < 0) {
        /* Silence notch right after a bump/threshold slam -> huge perceptual contrast over Turbo purr! */
        want_l = 0U;
        want_r = 0U;
    } else if (imu_tilt_deg > 12.0f) {
        /* Steep slope / tilt warning on right high-freq motor */
        float t = (imu_tilt_deg - 12.0f) / 23.0f;
        if (t > 1.0f) t = 1.0f;
        want_r = (uint8_t)(90.0f + t * 140.0f);
    } else if (driving_gamepad && turbo_active && fabsf(actual_vx_mps) > 0.20f) {
        /* Taut, refined Turbo engine purr: mostly RIGHT motor + whisper of LEFT so bass hammer stays free! */
        float sp = fabsf(actual_vx_mps) / 2.00f;
        if (sp > 1.0f) sp = 1.0f;
        want_l = (uint8_t)(16.0f + sp * 16.0f);  /* 16..32 (leaves 87% bass headroom for bumps!) */
        want_r = (uint8_t)(32.0f + sp * 38.0f);  /* 32..70 crisp engine rev feel */
    }

    /* 4. Immediate TX on urgent bump impact, otherwise <= 25 Hz + guaranteed double (0,0) STOP! */
    uint32_t min_interval = triggered_urgent ? 10U : 40U;
    if ((now_ms - g_last_tx_ms) < min_interval) return;

    bool changed = (want_l != g_sent_l || want_r != g_sent_r);
    if (changed) {
        usbh_xbox_send_rumble(&g_usbh_fs, want_l, want_r);
        g_sent_l = want_l;
        g_sent_r = want_r;
        g_last_tx_ms = now_ms;
        g_stop_repeats = (want_l == 0U && want_r == 0U) ? 1U : 0U;
    } else if (want_l == 0U && want_r == 0U && g_stop_repeats > 0U) {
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
