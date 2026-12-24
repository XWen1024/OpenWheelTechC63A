#ifndef OWT_INDICATOR_DRV_H
#define OWT_INDICATOR_DRV_H

#include <stdint.h>
#include <stdbool.h>
#include "safety_kernel.h"
#include "param_store.h"

typedef enum {
    OWT_TONE_NONE = 0,
    OWT_TONE_BOOT_OK,
    OWT_TONE_ESTOP_TRIP,
    OWT_TONE_FAULT,
    OWT_TONE_CLEAR_OK,
    OWT_TONE_CLICK,
    OWT_TONE_GEAR_SHIFT,
    OWT_TONE_LOW_BATT
} owt_tone_id_t;

void indicator_init(void);
void indicator_play_tone(owt_tone_id_t tone, bool muted);
void indicator_set_ros_rgb_override(bool enable, uint8_t r, uint8_t g, uint8_t b, uint32_t now_ms);
void indicator_tick_100hz(uint32_t now_ms, const owt_params_t *p,
                          owt_safety_state_t state, uint32_t warnings);

#endif /* OWT_INDICATOR_DRV_H */
