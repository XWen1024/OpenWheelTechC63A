#ifndef OWT_USB_GAMEPAD_HOST_H
#define OWT_USB_GAMEPAD_HOST_H

#include <stdint.h>
#include <stdbool.h>
#include "gamepad_parser.h"
#include "param_store.h"
#include "usbh_xbox_universal.h"

void usb_gamepad_init(void);
void usb_gamepad_poll_fast(void);
void usb_gamepad_tick_100hz(const owt_params_t *p, uint32_t now_ms);
void usb_gamepad_rumble_pulse(uint8_t left_mag, uint8_t right_mag, uint16_t dur_ms, uint32_t now_ms);

/* IMU + Speed tactile haptic feedback (bump/impact thump, steep tilt buzz, Turbo/speed hum) */
void usb_gamepad_update_haptics(uint32_t now_ms, float imu_accel_g, float imu_tilt_deg,
                                float actual_vx_mps, bool driving_gamepad, bool turbo_active);

owt_gamepad_state_t      *usb_gamepad_state(void);
const USBH_HandleTypeDef *usb_gamepad_usbh_handle(void);

#endif /* OWT_USB_GAMEPAD_HOST_H */
