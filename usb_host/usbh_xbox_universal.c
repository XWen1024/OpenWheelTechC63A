#include "usbh_xbox_universal.h"
#include <string.h>

typedef enum {
    XPAD_STATE_INIT_OUT = 0,
    XPAD_STATE_IDLE,
    XPAD_STATE_POLL_IN,
    XPAD_STATE_WAIT_IN,
    XPAD_STATE_SEND_OUT,
    XPAD_STATE_WAIT_OUT
} xpad_fsm_t;

typedef struct {
    owt_pad_proto_t proto;
    uint8_t  in_pipe;
    uint8_t  out_pipe;
    uint8_t  in_ep;
    uint8_t  out_ep;
    uint16_t in_mps;
    uint16_t out_mps;
    uint16_t poll_ms;
    bool     has_out_ep;

    xpad_fsm_t fsm;
    uint32_t   last_poll_timer;
    uint8_t    gip_seq;
    uint8_t    rx_buf[64];
    uint8_t    tx_buf[16];
    uint8_t    tx_len;
    bool       tx_pending;
} xpad_ctx_t;

static owt_usb_pad_rx_cb   g_rx_cb   = NULL;
static owt_usb_pad_conn_cb g_conn_cb = NULL;

void usbh_xbox_set_callbacks(owt_usb_pad_rx_cb rx_cb, owt_usb_pad_conn_cb conn_cb) {
    g_rx_cb   = rx_cb;
    g_conn_cb = conn_cb;
}

static bool find_interface_and_proto(USBH_HandleTypeDef *phost, bool is_hid_class,
                                     uint8_t *itf_out, owt_pad_proto_t *proto_out) {
    uint8_t num_itf = phost->device.CfgDesc.bNumInterfaces;
    if (num_itf > USBH_MAX_NUM_INTERFACES) num_itf = USBH_MAX_NUM_INTERFACES;

    if (!is_hid_class) {
        /* Pass 1: exact standard Xbox XInput Wired (FF/5D/01) */
        for (uint8_t i = 0U; i < num_itf; i++) {
            USBH_InterfaceDescTypeDef *d = &phost->device.CfgDesc.Itf_Desc[i];
            if (d->bInterfaceClass == 0xFFU && d->bInterfaceSubClass == 0x5DU &&
                d->bInterfaceProtocol == 0x01U) {
                *itf_out = i; *proto_out = OWT_PAD_XINPUT_WIRED; return true;
            }
        }
        /* Pass 2: Xbox 360 2.4G Wireless Receiver (FF/5D/81) */
        for (uint8_t i = 0U; i < num_itf; i++) {
            USBH_InterfaceDescTypeDef *d = &phost->device.CfgDesc.Itf_Desc[i];
            if (d->bInterfaceClass == 0xFFU && d->bInterfaceSubClass == 0x5DU &&
                d->bInterfaceProtocol == 0x81U) {
                *itf_out = i; *proto_out = OWT_PAD_XINPUT_WIRELESS; return true;
            }
        }
        /* Pass 3: Xbox One / Series X|S GIP (FF/47/D0) */
        for (uint8_t i = 0U; i < num_itf; i++) {
            USBH_InterfaceDescTypeDef *d = &phost->device.CfgDesc.Itf_Desc[i];
            if (d->bInterfaceClass == 0xFFU && d->bInterfaceSubClass == 0x47U &&
                d->bInterfaceProtocol == 0xD0U) {
                *itf_out = i; *proto_out = OWT_PAD_XBOX_ONE_GIP; return true;
            }
        }
        /* Pass 4: Fallback — any Vendor 0xFF interface with an Interrupt-IN endpoint */
        for (uint8_t i = 0U; i < num_itf; i++) {
            USBH_InterfaceDescTypeDef *d = &phost->device.CfgDesc.Itf_Desc[i];
            if (d->bInterfaceClass == 0xFFU) {
                for (uint8_t e = 0U; e < d->bNumEndpoints && e < USBH_MAX_NUM_ENDPOINTS; e++) {
                    if ((d->Ep_Desc[e].bmAttributes & 0x03U) == USB_EP_TYPE_INTR &&
                        (d->Ep_Desc[e].bEndpointAddress & 0x80U) != 0U) {
                        *itf_out = i; *proto_out = OWT_PAD_XINPUT_WIRED; return true;
                    }
                }
            }
        }
        return false;
    } else {
        /* Generic USB HID Gamepad (Class 0x03, prefer Non-Boot Protocol 0x00) */
        for (uint8_t pass = 0U; pass < 2U; pass++) {
            for (uint8_t i = 0U; i < num_itf; i++) {
                USBH_InterfaceDescTypeDef *d = &phost->device.CfgDesc.Itf_Desc[i];
                if (d->bInterfaceClass == 0x03U && (pass == 1U || d->bInterfaceProtocol == 0x00U)) {
                    for (uint8_t e = 0U; e < d->bNumEndpoints && e < USBH_MAX_NUM_ENDPOINTS; e++) {
                        if ((d->Ep_Desc[e].bmAttributes & 0x03U) == USB_EP_TYPE_INTR &&
                            (d->Ep_Desc[e].bEndpointAddress & 0x80U) != 0U) {
                            *itf_out = i; *proto_out = OWT_PAD_HID_GENERIC; return true;
                        }
                    }
                }
            }
        }
        return false;
    }
}

static USBH_StatusTypeDef xpad_init_common(USBH_HandleTypeDef *phost, bool is_hid_class) {
    uint8_t itf = 0U;
    owt_pad_proto_t proto = OWT_PAD_NONE;
    if (!find_interface_and_proto(phost, is_hid_class, &itf, &proto)) {
        return USBH_FAIL;
    }

    if (USBH_SelectInterface(phost, itf) != USBH_OK) {
        return USBH_FAIL;
    }

    xpad_ctx_t *ctx = (xpad_ctx_t *)USBH_malloc(sizeof(xpad_ctx_t));
    if (!ctx) return USBH_FAIL;
    memset(ctx, 0, sizeof(*ctx));
    ctx->proto   = proto;
    ctx->poll_ms = 8U;

    USBH_InterfaceDescTypeDef *d = &phost->device.CfgDesc.Itf_Desc[itf];
    uint8_t num_ep = d->bNumEndpoints;
    if (num_ep > USBH_MAX_NUM_ENDPOINTS) num_ep = USBH_MAX_NUM_ENDPOINTS;

    for (uint8_t e = 0U; e < num_ep; e++) {
        USBH_EpDescTypeDef *ep = &d->Ep_Desc[e];
        if ((ep->bmAttributes & 0x03U) != USB_EP_TYPE_INTR) continue;
        if ((ep->bEndpointAddress & 0x80U) != 0U) {
            if (ctx->in_ep == 0U) {
                ctx->in_ep   = ep->bEndpointAddress;
                ctx->in_mps  = (ep->wMaxPacketSize > sizeof(ctx->rx_buf)) ? sizeof(ctx->rx_buf) : ep->wMaxPacketSize;
                ctx->poll_ms = (ep->bInterval < 4U) ? 4U : ep->bInterval;
            }
        } else {
            if (ctx->out_ep == 0U) {
                ctx->out_ep     = ep->bEndpointAddress;
                ctx->out_mps    = (ep->wMaxPacketSize > sizeof(ctx->tx_buf)) ? sizeof(ctx->tx_buf) : ep->wMaxPacketSize;
                ctx->has_out_ep = true;
            }
        }
    }

    if (ctx->in_ep == 0U) {
        USBH_free(ctx);
        return USBH_FAIL;
    }

    ctx->in_pipe = USBH_AllocPipe(phost, ctx->in_ep);
    USBH_OpenPipe(phost, ctx->in_pipe, ctx->in_ep, phost->device.address,
                  phost->device.speed, USB_EP_TYPE_INTR, ctx->in_mps);
    USBH_LL_SetToggle(phost, ctx->in_pipe, 0U);

    if (ctx->has_out_ep) {
        ctx->out_pipe = USBH_AllocPipe(phost, ctx->out_ep);
        USBH_OpenPipe(phost, ctx->out_pipe, ctx->out_ep, phost->device.address,
                      phost->device.speed, USB_EP_TYPE_INTR, ctx->out_mps);
        USBH_LL_SetToggle(phost, ctx->out_pipe, 0U);
    }

    /* Queue initial wake/LED packet for Xbox controllers */
    if (ctx->has_out_ep && proto == OWT_PAD_XBOX_ONE_GIP) {
        /* GIP Power-On command (required by Xbox One & Series X|S over USB!) */
        ctx->tx_buf[0] = 0x05U;
        ctx->tx_buf[1] = 0x20U;
        ctx->tx_buf[2] = ctx->gip_seq++;
        ctx->tx_buf[3] = 0x01U;
        ctx->tx_buf[4] = 0x00U;
        ctx->tx_len     = 5U;
        ctx->tx_pending = true;
        ctx->fsm        = XPAD_STATE_INIT_OUT;
    } else if (ctx->has_out_ep && proto == OWT_PAD_XINPUT_WIRED) {
        /* Set Xbox 360 / XInput Player 1 solid LED (pattern 0x06) */
        ctx->tx_buf[0]  = 0x01U;
        ctx->tx_buf[1]  = 0x03U;
        ctx->tx_buf[2]  = 0x06U;
        ctx->tx_len     = 3U;
        ctx->tx_pending = true;
        ctx->fsm        = XPAD_STATE_INIT_OUT;
    } else {
        ctx->fsm = XPAD_STATE_POLL_IN;
    }

    phost->pActiveClass->pData = ctx;

    if (g_conn_cb) {
        g_conn_cb(true, proto, phost->device.DevDesc.idVendor, phost->device.DevDesc.idProduct);
    }
    return USBH_OK;
}

static USBH_StatusTypeDef xpad_init_vendor(USBH_HandleTypeDef *phost) {
    return xpad_init_common(phost, false);
}

static USBH_StatusTypeDef xpad_init_hid(USBH_HandleTypeDef *phost) {
    return xpad_init_common(phost, true);
}

static USBH_StatusTypeDef xpad_deinit(USBH_HandleTypeDef *phost) {
    if (phost->pActiveClass && phost->pActiveClass->pData) {
        xpad_ctx_t *ctx = (xpad_ctx_t *)phost->pActiveClass->pData;
        if (ctx->in_pipe != 0U) {
            USBH_ClosePipe(phost, ctx->in_pipe);
            USBH_FreePipe(phost, ctx->in_pipe);
        }
        if (ctx->has_out_ep && ctx->out_pipe != 0U) {
            USBH_ClosePipe(phost, ctx->out_pipe);
            USBH_FreePipe(phost, ctx->out_pipe);
        }
        USBH_free(ctx);
        phost->pActiveClass->pData = NULL;
    }
    if (g_conn_cb) {
        g_conn_cb(false, OWT_PAD_NONE, 0U, 0U);
    }
    return USBH_OK;
}

static USBH_StatusTypeDef xpad_requests(USBH_HandleTypeDef *phost) {
    (void)phost;
    return USBH_OK;
}

static USBH_StatusTypeDef xpad_sof(USBH_HandleTypeDef *phost) {
    (void)phost;
    return USBH_OK;
}

static USBH_StatusTypeDef xpad_bgnd(USBH_HandleTypeDef *phost) {
    xpad_ctx_t *ctx = (xpad_ctx_t *)phost->pActiveClass->pData;
    if (!ctx) return USBH_FAIL;

    switch (ctx->fsm) {
        case XPAD_STATE_INIT_OUT:
        case XPAD_STATE_SEND_OUT:
            if (ctx->has_out_ep && ctx->tx_pending) {
                ctx->tx_pending = false;
                USBH_InterruptSendData(phost, ctx->tx_buf, ctx->tx_len, ctx->out_pipe);
                ctx->last_poll_timer = phost->Timer;
                ctx->fsm = XPAD_STATE_WAIT_OUT;
            } else {
                ctx->fsm = XPAD_STATE_POLL_IN;
            }
            break;

        case XPAD_STATE_WAIT_OUT: {
            USBH_URBStateTypeDef urb = USBH_LL_GetURBState(phost, ctx->out_pipe);
            if (urb == USBH_URB_DONE || urb == USBH_URB_STALL || urb == USBH_URB_ERROR ||
                (phost->Timer - ctx->last_poll_timer) >= 30U) {
                ctx->fsm = XPAD_STATE_POLL_IN;
            }
            break;
        }

        case XPAD_STATE_IDLE:
            if (ctx->has_out_ep && ctx->tx_pending) {
                ctx->fsm = XPAD_STATE_SEND_OUT;
            } else if ((phost->Timer - ctx->last_poll_timer) >= ctx->poll_ms) {
                ctx->fsm = XPAD_STATE_POLL_IN;
            }
            break;

        case XPAD_STATE_POLL_IN:
            USBH_InterruptReceiveData(phost, ctx->rx_buf, (uint8_t)ctx->in_mps, ctx->in_pipe);
            ctx->last_poll_timer = phost->Timer;
            ctx->fsm = XPAD_STATE_WAIT_IN;
            break;

        case XPAD_STATE_WAIT_IN: {
            USBH_URBStateTypeDef urb = USBH_LL_GetURBState(phost, ctx->in_pipe);
            if (urb == USBH_URB_DONE) {
                uint32_t rx_len = USBH_LL_GetLastXferSize(phost, ctx->in_pipe);
                if (rx_len > 0U && g_rx_cb) {
                    g_rx_cb(ctx->proto,
                            phost->device.DevDesc.idVendor,
                            phost->device.DevDesc.idProduct,
                            ctx->rx_buf, (size_t)rx_len);
                }
                ctx->fsm = XPAD_STATE_IDLE;
            } else if (urb == USBH_URB_STALL) {
                (void)USBH_ClrFeature(phost, ctx->in_ep);
                ctx->fsm = XPAD_STATE_IDLE;
            } else if (urb == USBH_URB_ERROR || (phost->Timer - ctx->last_poll_timer) >= 100U) {
                ctx->fsm = XPAD_STATE_IDLE;
            }
            break;
        }
    }
    return USBH_OK;
}

void usbh_xbox_send_rumble(USBH_HandleTypeDef *phost, uint8_t left_mag, uint8_t right_mag) {
    if (!phost || !phost->pActiveClass || !phost->pActiveClass->pData) return;
    xpad_ctx_t *ctx = (xpad_ctx_t *)phost->pActiveClass->pData;
    if (!ctx->has_out_ep) return;

    if (ctx->proto == OWT_PAD_XINPUT_WIRED) {
        /* Standard XInput rumble packet (8 bytes) */
        memset(ctx->tx_buf, 0, 8U);
        ctx->tx_buf[0]  = 0x00U;
        ctx->tx_buf[1]  = 0x08U;
        ctx->tx_buf[3]  = left_mag;
        ctx->tx_buf[4]  = right_mag;
        ctx->tx_len     = 8U;
        ctx->tx_pending = true;
    } else if (ctx->proto == OWT_PAD_XBOX_ONE_GIP) {
        /* GIP rumble packet (13 bytes) */
        memset(ctx->tx_buf, 0, 13U);
        ctx->tx_buf[0]  = 0x09U;
        ctx->tx_buf[1]  = 0x00U;
        ctx->tx_buf[2]  = ctx->gip_seq++;
        ctx->tx_buf[3]  = 0x09U;
        ctx->tx_buf[4]  = 0x00U;
        ctx->tx_buf[5]  = 0x0FU; /* Enable motors */
        ctx->tx_buf[8]  = left_mag / 2U;
        ctx->tx_buf[9]  = right_mag / 2U;
        ctx->tx_buf[10] = 0x10U; /* ~160 ms pulse */
        ctx->tx_buf[11] = 0x00U;
        ctx->tx_buf[12] = 0x01U;
        ctx->tx_len     = 13U;
        ctx->tx_pending = true;
    }
}

void usbh_xbox_send_led(USBH_HandleTypeDef *phost, uint8_t pattern) {
    if (!phost || !phost->pActiveClass || !phost->pActiveClass->pData) return;
    xpad_ctx_t *ctx = (xpad_ctx_t *)phost->pActiveClass->pData;
    if (!ctx->has_out_ep || ctx->proto != OWT_PAD_XINPUT_WIRED) return;

    ctx->tx_buf[0]  = 0x01U;
    ctx->tx_buf[1]  = 0x03U;
    ctx->tx_buf[2]  = pattern;
    ctx->tx_len     = 3U;
    ctx->tx_pending = true;
}

USBH_ClassTypeDef USBH_XBOX_UNIVERSAL_CLASS = {
    "XBOX_UNIV",
    0xFFU,
    xpad_init_vendor,
    xpad_deinit,
    xpad_requests,
    xpad_bgnd,
    xpad_sof,
    NULL
};

USBH_ClassTypeDef USBH_HID_GAMEPAD_CLASS = {
    "HID_PAD",
    0x03U,
    xpad_init_hid,
    xpad_deinit,
    xpad_requests,
    xpad_bgnd,
    xpad_sof,
    NULL
};
