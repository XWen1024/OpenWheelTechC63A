#ifndef OWT_USBH_XBOX_UNIVERSAL_H
#define OWT_USBH_XBOX_UNIVERSAL_H

#include "usbh_core.h"
#include "gamepad_parser.h"

/* Two registered USBH classes sharing one universal engine:
 *  - USBH_XBOX_UNIVERSAL_CLASS (Class 0xFF): XInput Wired (FF/5D/01), X360 2.4G Wireless (FF/5D/81),
 *                                            Xbox One / Series X|S GIP (FF/47/D0)
 *  - USBH_HID_GAMEPAD_CLASS    (Class 0x03): Generic USB HID / DirectInput gamepads */
extern USBH_ClassTypeDef USBH_XBOX_UNIVERSAL_CLASS;
extern USBH_ClassTypeDef USBH_HID_GAMEPAD_CLASS;

typedef void (*owt_usb_pad_rx_cb)(owt_pad_proto_t proto, uint16_t vid, uint16_t pid,
                                  const uint8_t *data, size_t len);
typedef void (*owt_usb_pad_conn_cb)(bool connected, owt_pad_proto_t proto, uint16_t vid, uint16_t pid);

void usbh_xbox_set_callbacks(owt_usb_pad_rx_cb rx_cb, owt_usb_pad_conn_cb conn_cb);

/* Queue a non-blocking rumble or Player-1 LED command to the active Xbox controller */
void usbh_xbox_send_rumble(USBH_HandleTypeDef *phost, uint8_t left_mag, uint8_t right_mag);
void usbh_xbox_send_led(USBH_HandleTypeDef *phost, uint8_t pattern);

#endif /* OWT_USBH_XBOX_UNIVERSAL_H */
