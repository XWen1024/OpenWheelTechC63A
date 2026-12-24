#include "usbh_core.h"
#include "board_c63a_hw11.h"
#include "bsp_clock_time.h"
#include "bsp_watchdog_crash.h"

HCD_HandleTypeDef g_hhcd_fs;

/* Deterministic static pool for USBH class handle (zero heap malloc!) */
static uint32_t g_usbh_pool[64]; /* 256 bytes, 4-byte aligned */
static bool     g_usbh_pool_in_use = false;

void *owt_usbh_static_alloc(size_t size) {
    if (g_usbh_pool_in_use || size > sizeof(g_usbh_pool)) {
        return NULL;
    }
    g_usbh_pool_in_use = true;
    memset(g_usbh_pool, 0, sizeof(g_usbh_pool));
    return (void *)g_usbh_pool;
}

void owt_usbh_static_free(void *ptr) {
    if (ptr == (void *)g_usbh_pool) {
        g_usbh_pool_in_use = false;
    }
}

static USBH_StatusTypeDef map_hal_status(HAL_StatusTypeDef st) {
    switch (st) {
        case HAL_OK:      return USBH_OK;
        case HAL_BUSY:    return USBH_BUSY;
        default:          return USBH_FAIL;
    }
}

void HAL_HCD_MspInit(HCD_HandleTypeDef *hcdHandle) {
    if (hcdHandle->Instance == USB_OTG_FS) {
        __HAL_RCC_GPIOA_CLK_ENABLE();
        __HAL_RCC_USB_OTG_FS_CLK_ENABLE();

        GPIO_InitTypeDef g = {0};
        g.Pin       = GPIO_PIN_11 | GPIO_PIN_12;
        g.Mode      = GPIO_MODE_AF_PP;
        g.Pull      = GPIO_NOPULL;
        g.Speed     = GPIO_SPEED_FREQ_VERY_HIGH;
        g.Alternate = GPIO_AF10_OTG_FS;
        HAL_GPIO_Init(GPIOA, &g);

        HAL_NVIC_SetPriority(OTG_FS_IRQn, OWT_PRIO_USB, 0U);
        HAL_NVIC_EnableIRQ(OTG_FS_IRQn);
    }
}

void HAL_HCD_MspDeInit(HCD_HandleTypeDef *hcdHandle) {
    if (hcdHandle->Instance == USB_OTG_FS) {
        __HAL_RCC_USB_OTG_FS_CLK_DISABLE();
        HAL_GPIO_DeInit(GPIOA, GPIO_PIN_11 | GPIO_PIN_12);
        HAL_NVIC_DisableIRQ(OTG_FS_IRQn);
    }
}

void HAL_HCD_SOF_Callback(HCD_HandleTypeDef *hhcd) {
    USBH_LL_IncTimer((USBH_HandleTypeDef *)hhcd->pData);
}

void HAL_HCD_Connect_Callback(HCD_HandleTypeDef *hhcd) {
    USBH_LL_Connect((USBH_HandleTypeDef *)hhcd->pData);
}

void HAL_HCD_Disconnect_Callback(HCD_HandleTypeDef *hhcd) {
    USBH_LL_Disconnect((USBH_HandleTypeDef *)hhcd->pData);
}

void HAL_HCD_PortEnabled_Callback(HCD_HandleTypeDef *hhcd) {
    USBH_LL_PortEnabled((USBH_HandleTypeDef *)hhcd->pData);
}

void HAL_HCD_PortDisabled_Callback(HCD_HandleTypeDef *hhcd) {
    USBH_LL_PortDisabled((USBH_HandleTypeDef *)hhcd->pData);
}

void HAL_HCD_HC_NotifyURBChange_Callback(HCD_HandleTypeDef *hhcd, uint8_t chnum,
                                         HCD_URBStateTypeDef urb_state) {
    (void)hhcd;
    (void)chnum;
    (void)urb_state;
}

USBH_StatusTypeDef USBH_LL_Init(USBH_HandleTypeDef *phost) {
    if (phost->id == HOST_FS) {
        g_hhcd_fs.pData = phost;
        phost->pData    = &g_hhcd_fs;

        g_hhcd_fs.Instance           = USB_OTG_FS;
        g_hhcd_fs.Init.Host_channels = 8U;
        g_hhcd_fs.Init.speed         = HCD_SPEED_FULL;
        g_hhcd_fs.Init.dma_enable    = DISABLE;
        g_hhcd_fs.Init.phy_itface    = HCD_PHY_EMBEDDED;
        g_hhcd_fs.Init.Sof_enable    = ENABLE;
        if (HAL_HCD_Init(&g_hhcd_fs) != HAL_OK) {
            return USBH_FAIL;
        }
        USBH_LL_SetTimer(phost, HAL_HCD_GetCurrentFrame(&g_hhcd_fs));
    }
    return USBH_OK;
}

USBH_StatusTypeDef USBH_LL_DeInit(USBH_HandleTypeDef *phost) {
    return map_hal_status(HAL_HCD_DeInit((HCD_HandleTypeDef *)phost->pData));
}

USBH_StatusTypeDef USBH_LL_Start(USBH_HandleTypeDef *phost) {
    return map_hal_status(HAL_HCD_Start((HCD_HandleTypeDef *)phost->pData));
}

USBH_StatusTypeDef USBH_LL_Stop(USBH_HandleTypeDef *phost) {
    return map_hal_status(HAL_HCD_Stop((HCD_HandleTypeDef *)phost->pData));
}

USBH_SpeedTypeDef USBH_LL_GetSpeed(USBH_HandleTypeDef *phost) {
    switch (HAL_HCD_GetCurrentSpeed((HCD_HandleTypeDef *)phost->pData)) {
        case 0U: return USBH_SPEED_HIGH;
        case 2U: return USBH_SPEED_LOW;
        default: return USBH_SPEED_FULL;
    }
}

USBH_StatusTypeDef USBH_LL_ResetPort(USBH_HandleTypeDef *phost) {
    return map_hal_status(HAL_HCD_ResetPort((HCD_HandleTypeDef *)phost->pData));
}

uint32_t USBH_LL_GetLastXferSize(USBH_HandleTypeDef *phost, uint8_t pipe) {
    return HAL_HCD_HC_GetXferCount((HCD_HandleTypeDef *)phost->pData, pipe);
}

USBH_StatusTypeDef USBH_LL_OpenPipe(USBH_HandleTypeDef *phost, uint8_t pipe, uint8_t epnum,
                                    uint8_t dev_address, uint8_t speed, uint8_t ep_type,
                                    uint16_t mps) {
    return map_hal_status(HAL_HCD_HC_Init((HCD_HandleTypeDef *)phost->pData,
                                          pipe, epnum, dev_address, speed, ep_type, mps));
}

USBH_StatusTypeDef USBH_LL_ClosePipe(USBH_HandleTypeDef *phost, uint8_t pipe) {
    return map_hal_status(HAL_HCD_HC_Halt((HCD_HandleTypeDef *)phost->pData, pipe));
}

USBH_StatusTypeDef USBH_LL_ActivatePipe(USBH_HandleTypeDef *phost, uint8_t pipe) {
    (void)phost;
    (void)pipe;
    return USBH_OK;
}

USBH_StatusTypeDef USBH_LL_SubmitURB(USBH_HandleTypeDef *phost, uint8_t pipe, uint8_t direction,
                                     uint8_t ep_type, uint8_t token, uint8_t *pbuff,
                                     uint16_t length, uint8_t do_ping) {
    return map_hal_status(HAL_HCD_HC_SubmitRequest((HCD_HandleTypeDef *)phost->pData,
                                                   pipe, direction, ep_type, token,
                                                   pbuff, length, do_ping));
}

USBH_URBStateTypeDef USBH_LL_GetURBState(USBH_HandleTypeDef *phost, uint8_t pipe) {
    return (USBH_URBStateTypeDef)HAL_HCD_HC_GetURBState((HCD_HandleTypeDef *)phost->pData, pipe);
}

USBH_StatusTypeDef USBH_LL_DriverVBUS(USBH_HandleTypeDef *phost, uint8_t state) {
    /* C63A USB_OTG_FS 5V VBUS is hard-wired; avoid blocking HAL_Delay(200)! */
    (void)phost;
    (void)state;
    return USBH_OK;
}

USBH_StatusTypeDef USBH_LL_SetToggle(USBH_HandleTypeDef *phost, uint8_t pipe, uint8_t toggle) {
    HCD_HandleTypeDef *h = (HCD_HandleTypeDef *)phost->pData;
    if (h->hc[pipe].ep_is_in) {
        h->hc[pipe].toggle_in = toggle;
    } else {
        h->hc[pipe].toggle_out = toggle;
    }
    return USBH_OK;
}

uint8_t USBH_LL_GetToggle(USBH_HandleTypeDef *phost, uint8_t pipe) {
    HCD_HandleTypeDef *h = (HCD_HandleTypeDef *)phost->pData;
    return h->hc[pipe].ep_is_in ? h->hc[pipe].toggle_in : h->hc[pipe].toggle_out;
}

void USBH_Delay(uint32_t Delay) {
    /* Feed IWDG safely during rare USB enumeration reset waits */
    uint32_t t0 = bsp_millis();
    while ((bsp_millis() - t0) < Delay) {
        bsp_watchdog_feed();
    }
}
