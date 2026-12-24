#include "usbh_xbox_universal.h"
#include <string.h>

typedef enum {
    XPAD_STATE_INIT_STEP0 = 0,
    XPAD_STATE_INIT_STEP1,
    XPAD_STATE_IDLE,
    XPAD_STATE_POLL_IN,
    XPAD_STATE_WAIT_IN,
    XPAD_STATE_SEND_OUT,
    XPAD_STATE_WAIT_OUT
} xpad_fsm_t;

typedef struct {
    owt_pad_proto_t proto;
    uint8_t  selected_itf;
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
    uint8_t    last_urb;
    uint32_t   raw_rx_count;
    uint32_t   raw_nak_count;
    uint32_t   raw_err_count;
    uint8_t    last_raw_len;
    uint8_t    last_raw[32];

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

static bool itf_has_intr_in(const USBH_InterfaceDescTypeDef *d) {
    uint8_t nep = d->bNumEndpoints;
    if (nep > USBH_MAX_NUM_ENDPOINTS) nep = USBH_MAX_NUM_ENDPOINTS;
    for (uint8_t e = 0U; e < nep; e++) {
        if ((d->Ep_Desc[e].bmAttributes & 0x03U) == USB_EP_TYPE_INTR &&
            (d->Ep_Desc[e].bEndpointAddress & 0x80U) != 0U) {
            return true;
        }
    }
    return false;
}

static bool find_best_gamepad_interface(USBH_HandleTypeDef *phost,
                                        uint8_t *itf_out, owt_pad_proto_t *proto_out) {
    uint8_t num_itf = phost->device.CfgDesc.bNumInterfaces;
    if (num_itf > USBH_MAX_NUM_INTERFACES) num_itf = USBH_MAX_NUM_INTERFACES;

    /* Pass 1: Standard Xbox 360 / XInput Wired (FF/5D/01) */
    for (uint8_t i = 0U; i < num_itf; i++) {
        const USBH_InterfaceDescTypeDef *d = &phost->device.CfgDesc.Itf_Desc[i];
        if (d->bInterfaceClass == 0xFFU && d->bInterfaceSubClass == 0x5DU &&
            d->bInterfaceProtocol == 0x01U && itf_has_intr_in(d)) {
            *itf_out = i; *proto_out = OWT_PAD_XINPUT_WIRED; return true;
        }
    }
    /* Pass 2: Xbox 360 2.4G Wireless Receiver (FF/5D/81) */
    for (uint8_t i = 0U; i < num_itf; i++) {
        const USBH_InterfaceDescTypeDef *d = &phost->device.CfgDesc.Itf_Desc[i];
        if (d->bInterfaceClass == 0xFFU && d->bInterfaceSubClass == 0x5DU &&
            d->bInterfaceProtocol == 0x81U && itf_has_intr_in(d)) {
            *itf_out = i; *proto_out = OWT_PAD_XINPUT_WIRELESS; return true;
        }
    }
    /* Pass 3: Xbox One / Series X|S GIP (FF/47/D0) */
    for (uint8_t i = 0U; i < num_itf; i++) {
        const USBH_InterfaceDescTypeDef *d = &phost->device.CfgDesc.Itf_Desc[i];
        if (d->bInterfaceClass == 0xFFU && d->bInterfaceSubClass == 0x47U &&
            d->bInterfaceProtocol == 0xD0U && itf_has_intr_in(d)) {
            *itf_out = i; *proto_out = OWT_PAD_XBOX_ONE_GIP; return true;
        }
    }
    /* Pass 4: Generic HID Gamepad (Class 0x03, prefer Non-Boot Protocol 0x00) */
    for (uint8_t pass = 0U; pass < 2U; pass++) {
        for (uint8_t i = 0U; i < num_itf; i++) {
            const USBH_InterfaceDescTypeDef *d = &phost->device.CfgDesc.Itf_Desc[i];
            if (d->bInterfaceClass == 0x03U && (pass == 1U || d->bInterfaceProtocol == 0x00U) &&
                itf_has_intr_in(d)) {
                *itf_out = i; *proto_out = OWT_PAD_HID_GENERIC; return true;
            }
        }
    }
    /* Pass 5: Any Vendor 0xFF interface with Interrupt-IN endpoint */
    for (uint8_t i = 0U; i < num_itf; i++) {
        const USBH_InterfaceDescTypeDef *d = &phost->device.CfgDesc.Itf_Desc[i];
        if (d->bInterfaceClass == 0xFFU && itf_has_intr_in(d)) {
            *itf_out = i; *proto_out = OWT_PAD_XINPUT_WIRED; return true;
        }
    }
    return false;
}

static USBH_StatusTypeDef xpad_init_unified(USBH_HandleTypeDef *phost) {
    uint8_t itf = 0U;
    owt_pad_proto_t proto = OWT_PAD_NONE;
    if (!find_best_gamepad_interface(phost, &itf, &proto)) {
        return USBH_FAIL;
    }

    if (USBH_SelectInterface(phost, itf) != USBH_OK) {
        return USBH_FAIL;
    }

    xpad_ctx_t *ctx = (xpad_ctx_t *)USBH_malloc(sizeof(xpad_ctx_t));
    if (!ctx) return USBH_FAIL;
    memset(ctx, 0, sizeof(*ctx));
    ctx->proto        = proto;
    ctx->selected_itf = itf;
    ctx->poll_ms      = 8U;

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
                ctx->poll_ms = (ep->bInterval < 4U) ? 4U : ((ep->bInterval > 20U) ? 20U : ep->bInterval);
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

    /* Always start with clean silent init sequence (STOP rumble + LED / GIP wake) */
    if (ctx->has_out_ep && (proto == OWT_PAD_XINPUT_WIRED || proto == OWT_PAD_XBOX_ONE_GIP)) {
        ctx->fsm = XPAD_STATE_INIT_STEP0;
    } else {
        ctx->fsm = XPAD_STATE_POLL_IN;
    }

    phost->pActiveClass->pData = ctx;

    if (g_conn_cb) {
        g_conn_cb(true, proto, phost->device.DevDesc.idVendor, phost->device.DevDesc.idProduct);
    }
    return USBH_OK;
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
    if (phost->pUser) {
        phost->pUser(phost, HOST_USER_CLASS_ACTIVE);
    }
    return USBH_OK;
}

/* Keep SOF callback side-effect-free (no ISR-to-main FSM race!) */
static USBH_StatusTypeDef xpad_sof(USBH_HandleTypeDef *phost) {
    (void)phost;
    return USBH_OK;
}

static USBH_StatusTypeDef xpad_bgnd(USBH_HandleTypeDef *phost) {
    xpad_ctx_t *ctx = (xpad_ctx_t *)phost->pActiveClass->pData;
    if (!ctx) return USBH_FAIL;

    switch (ctx->fsm) {
        case XPAD_STATE_INIT_STEP0:
            /* Step 0: Force rumble OFF (XInput) or GIP Power-On (Xbox One/Series) */
            if (ctx->proto == OWT_PAD_XBOX_ONE_GIP) {
                ctx->tx_buf[0] = 0x05U; ctx->tx_buf[1] = 0x20U;
                ctx->tx_buf[2] = ctx->gip_seq++; ctx->tx_buf[3] = 0x01U; ctx->tx_buf[4] = 0x00U;
                ctx->tx_len = 5U;
            } else {
                memset(ctx->tx_buf, 0, 8U);
                ctx->tx_buf[0] = 0x00U; ctx->tx_buf[1] = 0x08U;
                ctx->tx_len = 8U;
            }
            USBH_InterruptSendData(phost, ctx->tx_buf, ctx->tx_len, ctx->out_pipe);
            ctx->last_poll_timer = phost->Timer;
            ctx->fsm = XPAD_STATE_INIT_STEP1;
            break;

        case XPAD_STATE_INIT_STEP1: {
            USBH_URBStateTypeDef urb = USBH_LL_GetURBState(phost, ctx->out_pipe);
            if (urb == USBH_URB_DONE || urb == USBH_URB_STALL || urb == USBH_URB_ERROR ||
                (phost->Timer - ctx->last_poll_timer) >= 30U) {
                if (ctx->proto == OWT_PAD_XINPUT_WIRED) {
                    /* Step 1: Set Player 1 Solid LED (01 03 06) */
                    ctx->tx_buf[0] = 0x01U; ctx->tx_buf[1] = 0x03U; ctx->tx_buf[2] = 0x06U;
                    ctx->tx_len = 3U;
                    ctx->tx_pending = true;
                    ctx->fsm = XPAD_STATE_SEND_OUT;
                } else {
                    ctx->fsm = XPAD_STATE_POLL_IN;
                }
            }
            break;
        }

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
            /* ALWAYS prioritize pending OUT commands (e.g. STOP RUMBLE!) so NAKs never starve them */
            if (ctx->has_out_ep && ctx->tx_pending) {
                ctx->fsm = XPAD_STATE_SEND_OUT;
                break;
            }
            USBH_InterruptReceiveData(phost, ctx->rx_buf, (uint8_t)ctx->in_mps, ctx->in_pipe);
            ctx->last_poll_timer = phost->Timer;
            ctx->fsm = XPAD_STATE_WAIT_IN;
            break;

        case XPAD_STATE_WAIT_IN: {
            USBH_URBStateTypeDef urb = USBH_LL_GetURBState(phost, ctx->in_pipe);
            ctx->last_urb = (uint8_t)urb;
            if (urb == USBH_URB_DONE) {
                uint32_t rx_len = USBH_LL_GetLastXferSize(phost, ctx->in_pipe);
                if (rx_len > 0U) {
                    ctx->raw_rx_count++;
                    uint8_t clen = (rx_len > sizeof(ctx->last_raw)) ? (uint8_t)sizeof(ctx->last_raw) : (uint8_t)rx_len;
                    ctx->last_raw_len = clen;
                    memcpy(ctx->last_raw, ctx->rx_buf, clen);
                    if (g_rx_cb) {
                        g_rx_cb(ctx->proto,
                                phost->device.DevDesc.idVendor,
                                phost->device.DevDesc.idProduct,
                                ctx->rx_buf, (size_t)rx_len);
                    }
                }
                ctx->fsm = XPAD_STATE_IDLE;
            } else if (urb == USBH_URB_STALL) {
                ctx->raw_err_count++;
                (void)USBH_ClrFeature(phost, ctx->in_ep);
                ctx->fsm = XPAD_STATE_IDLE;
            } else if (urb == USBH_URB_ERROR) {
                ctx->raw_err_count++;
                ctx->fsm = XPAD_STATE_IDLE;
            } else if (urb == USBH_URB_NOTREADY) {
                /* Device replied NAK (channel halted by HAL_HCD): go to IDLE for poll_ms */
                ctx->raw_nak_count++;
                ctx->fsm = XPAD_STATE_IDLE;
            } else if ((phost->Timer - ctx->last_poll_timer) >= 40U) {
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
        memset(ctx->tx_buf, 0, 8U);
        ctx->tx_buf[0]  = 0x00U;
        ctx->tx_buf[1]  = 0x08U;
        ctx->tx_buf[3]  = left_mag;
        ctx->tx_buf[4]  = right_mag;
        ctx->tx_len     = 8U;
        ctx->tx_pending = true;
    } else if (ctx->proto == OWT_PAD_XBOX_ONE_GIP) {
        memset(ctx->tx_buf, 0, 13U);
        ctx->tx_buf[0]  = 0x09U;
        ctx->tx_buf[1]  = 0x00U;
        ctx->tx_buf[2]  = ctx->gip_seq++;
        ctx->tx_buf[3]  = 0x09U;
        ctx->tx_buf[4]  = 0x00U;
        ctx->tx_buf[5]  = 0x0FU;
        ctx->tx_buf[8]  = left_mag / 2U;
        ctx->tx_buf[9]  = right_mag / 2U;
        ctx->tx_buf[10] = 0x10U;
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

void usbh_xbox_get_diag(const USBH_HandleTypeDef *phost, owt_usbh_diag_t *out) {
    if (!out) return;
    memset(out, 0, sizeof(*out));
    if (!phost || !phost->pActiveClass || !phost->pActiveClass->pData) return;
    const xpad_ctx_t *ctx = (const xpad_ctx_t *)phost->pActiveClass->pData;
    out->selected_itf  = ctx->selected_itf;
    out->in_ep         = ctx->in_ep;
    out->out_ep        = ctx->out_ep;
    out->in_mps        = ctx->in_mps;
    out->poll_ms       = ctx->poll_ms;
    out->last_urb      = ctx->last_urb;
    out->raw_rx_count  = ctx->raw_rx_count;
    out->raw_nak_count = ctx->raw_nak_count;
    out->raw_err_count = ctx->raw_err_count;
    out->last_raw_len  = ctx->last_raw_len;
    memcpy(out->last_raw, ctx->last_raw, sizeof(out->last_raw));
}

USBH_ClassTypeDef USBH_XBOX_UNIVERSAL_CLASS = {
    "XBOX_UNIV",
    0xFFU,
    xpad_init_unified,
    xpad_deinit,
    xpad_requests,
    xpad_bgnd,
    xpad_sof,
    NULL
};

USBH_ClassTypeDef USBH_HID_GAMEPAD_CLASS = {
    "HID_PAD",
    0x03U,
    xpad_init_unified,
    xpad_deinit,
    xpad_requests,
    xpad_bgnd,
    xpad_sof,
    NULL
};
