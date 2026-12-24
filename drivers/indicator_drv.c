#include "indicator_drv.h"
#include "bsp_gpio_io.h"

/* Non-blocking step-timed active buzzer sequencer (zero HAL_Delay!) */
typedef struct {
    uint16_t on_ms;
    uint16_t off_ms;
} tone_step_t;

static const tone_step_t s_boot_ok[]    = {{50, 40}, {80, 0}};
static const tone_step_t s_estop_trip[] = {{140, 60}, {140, 0}};
static const tone_step_t s_fault[]      = {{90, 50}, {90, 50}, {160, 0}};
static const tone_step_t s_clear_ok[]   = {{45, 35}, {45, 0}};
static const tone_step_t s_click[]      = {{20, 0}};
static const tone_step_t s_gear[]       = {{30, 30}, {30, 0}};
static const tone_step_t s_low_batt[]   = {{120, 120}, {120, 0}};

static const tone_step_t *g_seq = NULL;
static uint8_t  g_seq_len = 0U;
static uint8_t  g_seq_idx = 0U;
static bool     g_seq_in_off = false;
static uint32_t g_seq_step_end_ms = 0U;

static bool     g_ros_rgb_en = false;
static uint8_t  g_ros_r = 0U, g_ros_g = 0U, g_ros_b = 0U;
static uint32_t g_ros_rgb_ts = 0U;

static uint32_t g_led_last_ms = 0U;

void indicator_init(void) {
    g_seq = NULL;
    g_seq_len = 0U;
    g_ros_rgb_en = false;
    bsp_buzzer_set(false);
    bsp_led_set(true);
    bsp_rgb_set(0U, 0U, 0U);
}

void indicator_play_tone(owt_tone_id_t tone, bool muted) {
    if (muted) return;
    switch (tone) {
        case OWT_TONE_BOOT_OK:    g_seq = s_boot_ok;    g_seq_len = 2U; break;
        case OWT_TONE_ESTOP_TRIP: g_seq = s_estop_trip; g_seq_len = 2U; break;
        case OWT_TONE_FAULT:      g_seq = s_fault;      g_seq_len = 3U; break;
        case OWT_TONE_CLEAR_OK:   g_seq = s_clear_ok;   g_seq_len = 2U; break;
        case OWT_TONE_CLICK:      g_seq = s_click;      g_seq_len = 1U; break;
        case OWT_TONE_GEAR_SHIFT: g_seq = s_gear;       g_seq_len = 2U; break;
        case OWT_TONE_LOW_BATT:   g_seq = s_low_batt;   g_seq_len = 2U; break;
        default: return;
    }
    g_seq_idx = 0U;
    g_seq_in_off = false;
    g_seq_step_end_ms = 0U; /* Kick on next 100 Hz tick */
}

void indicator_set_ros_rgb_override(bool enable, uint8_t r, uint8_t g, uint8_t b, uint32_t now_ms) {
    g_ros_rgb_en = enable;
    g_ros_r = r;
    g_ros_g = g;
    g_ros_b = b;
    g_ros_rgb_ts = now_ms;
}

static uint8_t scale_ch(uint8_t c, uint8_t brightness) {
    return (uint8_t)(((uint32_t)c * brightness) / 255U);
}

void indicator_tick_100hz(uint32_t now_ms, const owt_params_t *p,
                          owt_safety_state_t state, uint32_t warnings) {
    /* 1. Buzzer sequencer */
    if (g_seq != NULL) {
        if (g_seq_step_end_ms == 0U) {
            bsp_buzzer_set(true);
            g_seq_step_end_ms = now_ms + g_seq[0].on_ms;
        } else if ((int32_t)(now_ms - g_seq_step_end_ms) >= 0) {
            if (!g_seq_in_off && g_seq[g_seq_idx].off_ms > 0U) {
                bsp_buzzer_set(false);
                g_seq_in_off = true;
                g_seq_step_end_ms = now_ms + g_seq[g_seq_idx].off_ms;
            } else {
                g_seq_idx++;
                g_seq_in_off = false;
                if (g_seq_idx >= g_seq_len) {
                    bsp_buzzer_set(false);
                    g_seq = NULL;
                } else {
                    bsp_buzzer_set(true);
                    g_seq_step_end_ms = now_ms + g_seq[g_seq_idx].on_ms;
                }
            }
        }
    }

    /* 2. Onboard blue LED (PD5): clean 1 Hz heartbeat in normal op, solid ON in fault */
    if (state == OWT_STATE_FAULT_LATCHED) {
        bsp_led_set(true);
    } else if ((now_ms - g_led_last_ms) >= 500U) {
        g_led_last_ms = now_ms;
        bsp_led_toggle();
    }

    /* 3. Solid-state semantic 24V RGB strip (STRICTLY NO pulsing/breathing!) */
    uint8_t bright = p ? p->rgb_brightness : 160U;
    uint8_t r = 0U, g = 0U, b = 0U;

    /* Safety faults ALWAYS override host RGB commands */
    if (state == OWT_STATE_FAULT_LATCHED) {
        r = 255U; g = 0U; b = 0U;             /* Solid Red: E-STOP / Fault */
    } else if (g_ros_rgb_en && (now_ms - g_ros_rgb_ts) < 30000U) {
        r = g_ros_r; g = g_ros_g; b = g_ros_b;
    } else if ((warnings & OWT_WARN_BATT_LOW) != 0U) {
        r = 255U; g = 90U; b = 0U;            /* Solid Deep Orange: Low Battery */
    } else {
        switch (state) {
            case OWT_STATE_BOOT_SELFTEST: r = 200U; g = 200U; b = 200U; break; /* Crisp White */
            case OWT_STATE_WAIT_DRIVE:    r = 255U; g = 140U; b = 0U;   break; /* Solid Amber */
            case OWT_STATE_SAFE_DISARMED: r = 0U;   g = 120U; b = 180U; break; /* Solid Cool Cyan */
            case OWT_STATE_ACTIVE_ROS:    r = 0U;   g = 220U; b = 80U;  break; /* Solid Emerald */
            case OWT_STATE_ACTIVE_GAMEPAD:r = 20U;  g = 100U; b = 255U; break; /* Solid Royal Blue */
            case OWT_STATE_ACTIVE_BENCH:  r = 210U; g = 0U;   b = 255U; break; /* Solid Violet */
            default:                      r = 255U; g = 0U;   b = 0U;   break;
        }
    }

    bsp_rgb_set(scale_ch(r, bright), scale_ch(g, bright), scale_ch(b, bright));
}
