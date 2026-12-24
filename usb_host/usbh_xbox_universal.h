#ifndef OWT_USBH_XBOX_UNIVERSAL_H
#define OWT_USBH_XBOX_UNIVERSAL_H

#include "usbh_core.h"
#include "gamepad_parser.h"

/* Two registered USBH classes sharing ONE unified multi-interface scanner:
 * Regardless of whether Itf[0] is Class 0xFF or Class 0x03 (e.g. composite 8BitDo/Xbox dongles),
 * BOTH entrypoints scan ALL interfaces in priority order:
 *   1. XInput Wired (FF/5D/01) -> 2. X360 2.4G (FF/5D/81) -> 3. Xbox One/Series GIP (FF/47/D0)
 *   4. Vendor 0xFF Intr-IN     -> 5. Generic USB HID Gamepad (Class 0x03) */
extern USBH_ClassTypeDef USBH_XBOX_UNIVERSAL_CLASS;
extern USBH_ClassTypeDef USBH_HID_GAMEPAD_CLASS;

typedef struct {
    uint8_t  selected_itf;
    uint8_t  in_ep;
    uint8_t  out_ep;
    uint16_t in_mps;
    uint16_t poll_ms;
    uint8_t  last_urb;
    uint32_t raw_rx_count;
    uint32_t raw_nak_count;
    uint32_t raw_err_count;
    uint8_t  last_raw_len;
    uint8_t  last_raw[32];
} owt_usbh_diag_t;

typedef void (*owt_usb_pad_rx_cb)(owt_pad_proto_t proto, uint16_t vid, uint16_t pid,
                                  const uint8_t *data, size_t len);
typedef void (*owt_usb_pad_conn_cb)(bool connected, owt_pad_proto_t proto, uint16_t vid, uint16_t pid);

void usbh_xbox_set_callbacks(owt_usb_pad_rx_cb rx_cb, owt_usb_pad_conn_cb conn_cb);
void usbh_xbox_send_rumble(USBH_HandleTypeDef *phost, uint8_t left_mag, uint8_t right_mag);
void usbh_xbox_send_led(USBH_HandleTypeDef *phost, uint8_t pattern);
void usbh_xbox_get_diag(const USBH_HandleTypeDef *phost, owt_usbh_diag_t *out);

#endif /* OWT_USBH_XBOX_UNIVERSAL_H */
