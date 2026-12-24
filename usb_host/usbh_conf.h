#ifndef OWT_USBH_CONF_H
#define OWT_USBH_CONF_H

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "stm32f4xx.h"
#include "stm32f4xx_hal.h"

/* Expanded limits vs stock Wheeltec (2 itf / 256B) so composite Xbox One / Series / 8BitDo pads enumerate! */
#define USBH_MAX_NUM_ENDPOINTS          4U
#define USBH_MAX_NUM_INTERFACES         8U
#define USBH_MAX_NUM_CONFIGURATION      1U
#define USBH_KEEP_CFG_DESCRIPTOR        1U
#define USBH_MAX_NUM_SUPPORTED_CLASS    2U /* 0xFF (Xbox XInput/X360/GIP) + 0x03 (Generic HID Gamepad) */
#define USBH_MAX_SIZE_CONFIGURATION     512U
#define USBH_MAX_DATA_BUFFER            512U
#define USBH_DEBUG_LEVEL                0U
#define USBH_USE_OS                     0U

#define HOST_HS                         0U
#define HOST_FS                         1U

/* Zero-heap static allocator for USBH class context (eliminates dynamic malloc fragmentation!) */
void *owt_usbh_static_alloc(size_t size);
void  owt_usbh_static_free(void *ptr);

#define USBH_malloc   owt_usbh_static_alloc
#define USBH_free     owt_usbh_static_free
#define USBH_memset   memset
#define USBH_memcpy   memcpy

#define USBH_UsrLog(...)   do {} while (0)
#define USBH_ErrLog(...)   do {} while (0)
#define USBH_DbgLog(...)   do {} while (0)

#endif /* OWT_USBH_CONF_H */
