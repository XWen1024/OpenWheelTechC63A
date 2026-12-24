#include "bsp_can.h"
#include "board_c63a_hw11.h"
#include "bsp_clock_time.h"
#include <string.h>

#define CAN2_RX_RING_CAP  64U
#define CAN1_RX_RING_CAP  16U
#define CAN2_MON_RING_CAP 64U
#define CAN2_TX_STUCK_MS  50U

static CAN_HandleTypeDef g_hcan1;
static CAN_HandleTypeDef g_hcan2;

/* Lock-free SPSC CAN frame rings (ISR producer, main-loop consumer) */
static owt_can_frame_t   g_can2_rx_buf[CAN2_RX_RING_CAP];
static volatile uint32_t g_can2_rx_head = 0U;
static volatile uint32_t g_can2_rx_tail = 0U;

static owt_can_frame_t   g_can1_rx_buf[CAN1_RX_RING_CAP];
static volatile uint32_t g_can1_rx_head = 0U;
static volatile uint32_t g_can1_rx_tail = 0U;

/* Live CAN2 monitor ring */
static owt_can_mon_entry_t g_mon_buf[CAN2_MON_RING_CAP];
static volatile uint32_t   g_mon_head = 0U;
static volatile uint32_t   g_mon_tail = 0U;
static volatile bool       g_mon_enabled = false;

static owt_can_stats_t g_can2_stats;
static uint32_t g_tx_mb_ts[3] = {0U, 0U, 0U};
static bool     g_tx_mb_armed[3] = {false, false, false};

static void mon_push(uint16_t std_id, uint8_t dlc, const uint8_t *data, uint8_t is_tx) {
    if (!g_mon_enabled) return;
    uint32_t h = g_mon_head;
    uint32_t t = g_mon_tail;
    if ((h - t) >= CAN2_MON_RING_CAP) {
        return; /* drop silently when monitor consumer lags */
    }
    owt_can_mon_entry_t *e = &g_mon_buf[h & (CAN2_MON_RING_CAP - 1U)];
    e->ts_ms  = bsp_millis();
    e->std_id = std_id;
    e->dlc    = (dlc > 8U) ? 8U : dlc;
    e->is_tx  = is_tx;
    memcpy(e->data, data, e->dlc);
    __DMB();
    g_mon_head = h + 1U;
}

static void can_apply_timing(CAN_HandleTypeDef *h, bool use_std_timing) {
    if (use_std_timing) {
        /* PCLK1 = 42 MHz: 42M / (6 * (1 + 11 + 2)) = 500 kbps, 85.7% sample point (CiA-301) */
        h->Init.Prescaler     = 6U;
        h->Init.SyncJumpWidth = CAN_SJW_1TQ;
        h->Init.TimeSeg1      = CAN_BS1_11TQ;
        h->Init.TimeSeg2      = CAN_BS2_2TQ;
    } else {
        /* Legacy Wheeltec timing: 42M / (12 * (1 + 3 + 3)) = 500 kbps, 57.1% sample point */
        h->Init.Prescaler     = 12U;
        h->Init.SyncJumpWidth = CAN_SJW_1TQ;
        h->Init.TimeSeg1      = CAN_BS1_3TQ;
        h->Init.TimeSeg2      = CAN_BS2_3TQ;
    }
    h->Init.Mode                 = CAN_MODE_NORMAL;
    h->Init.TimeTriggeredMode    = DISABLE;
    h->Init.AutoBusOff           = ENABLE;
    h->Init.AutoWakeUp           = DISABLE;
    h->Init.AutoRetransmission   = ENABLE;
    h->Init.ReceiveFifoLocked    = DISABLE;
    h->Init.TransmitFifoPriority = ENABLE;
}

static void can_gpio_init(void) {
    __HAL_RCC_CAN1_CLK_ENABLE();
    __HAL_RCC_CAN2_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();
    __HAL_RCC_GPIOD_CLK_ENABLE();

    GPIO_InitTypeDef g = {0};
    g.Mode  = GPIO_MODE_AF_PP;
    g.Pull  = GPIO_NOPULL;
    g.Speed = GPIO_SPEED_FREQ_VERY_HIGH;

    /* CAN1: PD0 (RX), PD1 (TX) */
    g.Pin       = GPIO_PIN_0 | GPIO_PIN_1;
    g.Alternate = GPIO_AF9_CAN1;
    HAL_GPIO_Init(GPIOD, &g);

    /* CAN2: PB12 (RX), PB13 (TX) */
    g.Pin       = GPIO_PIN_12 | GPIO_PIN_13;
    g.Alternate = GPIO_AF9_CAN2;
    HAL_GPIO_Init(GPIOB, &g);
}

static bool can_configure_filters(void) {
    CAN_FilterTypeDef f = {0};

    /* Bank 0 -> CAN1 FIFO0 (accept all standard frames) */
    f.FilterBank           = 0U;
    f.FilterMode           = CAN_FILTERMODE_IDMASK;
    f.FilterScale          = CAN_FILTERSCALE_32BIT;
    f.FilterIdHigh         = 0x0000U;
    f.FilterIdLow          = 0x0000U;
    f.FilterMaskIdHigh     = 0x0000U;
    f.FilterMaskIdLow      = 0x0000U;
    f.FilterFIFOAssignment = CAN_FILTER_FIFO0;
    f.FilterActivation     = ENABLE;
    f.SlaveStartFilterBank = 14U;
    if (HAL_CAN_ConfigFilter(&g_hcan1, &f) != HAL_OK) {
        return false;
    }

    /* Bank 14 -> CAN2 FIFO1 (accept all standard frames) */
    f.FilterBank           = 14U;
    f.FilterFIFOAssignment = CAN_FILTER_FIFO1;
    if (HAL_CAN_ConfigFilter(&g_hcan1, &f) != HAL_OK) {
        return false;
    }
    return true;
}

bool bsp_can_init(bool use_std_timing) {
    memset(&g_can2_stats, 0, sizeof(g_can2_stats));
    g_can2_stats.std_timing = use_std_timing;
    g_can2_rx_head = g_can2_rx_tail = 0U;
    g_can1_rx_head = g_can1_rx_tail = 0U;
    g_mon_head     = g_mon_tail     = 0U;

    can_gpio_init();

    g_hcan1.Instance = CAN1;
    can_apply_timing(&g_hcan1, use_std_timing);
    if (HAL_CAN_Init(&g_hcan1) != HAL_OK) {
        return false;
    }

    g_hcan2.Instance = CAN2;
    can_apply_timing(&g_hcan2, use_std_timing);
    if (HAL_CAN_Init(&g_hcan2) != HAL_OK) {
        return false;
    }

    if (!can_configure_filters()) {
        return false;
    }

    HAL_NVIC_SetPriority(CAN1_RX0_IRQn, OWT_PRIO_CAN2 + 1U, 0U);
    HAL_NVIC_EnableIRQ(CAN1_RX0_IRQn);

    HAL_NVIC_SetPriority(CAN2_RX1_IRQn, OWT_PRIO_CAN2, 0U);
    HAL_NVIC_EnableIRQ(CAN2_RX1_IRQn);

    HAL_NVIC_SetPriority(CAN2_SCE_IRQn, OWT_PRIO_CAN2, 0U);
    HAL_NVIC_EnableIRQ(CAN2_SCE_IRQn);

    (void)HAL_CAN_ActivateNotification(&g_hcan1, CAN_IT_RX_FIFO0_MSG_PENDING);
    (void)HAL_CAN_ActivateNotification(&g_hcan2,
                                       CAN_IT_RX_FIFO1_MSG_PENDING |
                                       CAN_IT_BUSOFF |
                                       CAN_IT_ERROR_PASSIVE |
                                       CAN_IT_ERROR);

    if (HAL_CAN_Start(&g_hcan1) != HAL_OK) return false;
    if (HAL_CAN_Start(&g_hcan2) != HAL_OK) return false;
    return true;
}

bool bsp_can2_reinit(bool use_std_timing) {
    HAL_NVIC_DisableIRQ(CAN2_RX1_IRQn);
    HAL_NVIC_DisableIRQ(CAN2_SCE_IRQn);
    (void)HAL_CAN_Stop(&g_hcan2);
    (void)HAL_CAN_DeInit(&g_hcan2);

    g_tx_mb_armed[0] = g_tx_mb_armed[1] = g_tx_mb_armed[2] = false;
    g_can2_stats.std_timing = use_std_timing;

    g_hcan2.Instance = CAN2;
    can_apply_timing(&g_hcan2, use_std_timing);
    if (HAL_CAN_Init(&g_hcan2) != HAL_OK) {
        return false;
    }
    (void)can_configure_filters();
    (void)HAL_CAN_ActivateNotification(&g_hcan2,
                                       CAN_IT_RX_FIFO1_MSG_PENDING |
                                       CAN_IT_BUSOFF |
                                       CAN_IT_ERROR_PASSIVE |
                                       CAN_IT_ERROR);
    HAL_NVIC_EnableIRQ(CAN2_RX1_IRQn);
    HAL_NVIC_EnableIRQ(CAN2_SCE_IRQn);
    return (HAL_CAN_Start(&g_hcan2) == HAL_OK);
}

/* Abort stuck TX mailboxes (>50 ms without ACK, e.g. 26V power OFF in Error Passive) */
void bsp_can2_housekeep(uint32_t now_ms) {
    uint32_t tsr = CAN2->TSR;
    static const uint32_t tme_bits[3] = {CAN_TSR_TME0, CAN_TSR_TME1, CAN_TSR_TME2};
    static const uint32_t mb_masks[3] = {CAN_TX_MAILBOX0, CAN_TX_MAILBOX1, CAN_TX_MAILBOX2};

    for (uint32_t i = 0U; i < 3U; i++) {
        if ((tsr & tme_bits[i]) != 0U) {
            g_tx_mb_armed[i] = false;
        } else if (g_tx_mb_armed[i] && (now_ms - g_tx_mb_ts[i]) >= CAN2_TX_STUCK_MS) {
            (void)HAL_CAN_AbortTxRequest(&g_hcan2, mb_masks[i]);
            g_tx_mb_armed[i] = false;
            g_can2_stats.tx_aborted++;
        }
    }

    uint32_t esr = CAN2->ESR;
    g_can2_stats.tec         = (uint8_t)((esr & CAN_ESR_TEC_Msk) >> CAN_ESR_TEC_Pos);
    g_can2_stats.rec         = (uint8_t)((esr & CAN_ESR_REC_Msk) >> CAN_ESR_REC_Pos);
    g_can2_stats.bus_off     = ((esr & CAN_ESR_BOFF) != 0U);
    g_can2_stats.err_passive = ((esr & CAN_ESR_EPVF) != 0U);
}

bool bsp_can2_send(const owt_can_frame_t *frame) {
    if (!frame) return false;
    uint32_t now_ms = bsp_millis();
    bsp_can2_housekeep(now_ms);

    /* Wait briefly (up to 1.5 ms) if all 3 mailboxes are busy — NEVER infinite loop! */
    uint32_t start_us = bsp_micros();
    while (HAL_CAN_GetTxMailboxesFreeLevel(&g_hcan2) == 0U) {
        if ((bsp_micros() - start_us) >= 1500U) {
            g_can2_stats.tx_fail++;
            return false;
        }
    }

    CAN_TxHeaderTypeDef hdr = {0};
    hdr.StdId              = frame->std_id & 0x7FFU;
    hdr.IDE                = CAN_ID_STD;
    hdr.RTR                = CAN_RTR_DATA;
    hdr.DLC                = (frame->dlc > 8U) ? 8U : frame->dlc;
    hdr.TransmitGlobalTime = DISABLE;

    uint32_t mb = 0U;
    uint8_t payload[8];
    memcpy(payload, frame->data, 8U);

    if (HAL_CAN_AddTxMessage(&g_hcan2, &hdr, payload, &mb) != HAL_OK) {
        g_can2_stats.tx_fail++;
        return false;
    }

    if (mb == CAN_TX_MAILBOX0)      { g_tx_mb_ts[0] = now_ms; g_tx_mb_armed[0] = true; }
    else if (mb == CAN_TX_MAILBOX1) { g_tx_mb_ts[1] = now_ms; g_tx_mb_armed[1] = true; }
    else if (mb == CAN_TX_MAILBOX2) { g_tx_mb_ts[2] = now_ms; g_tx_mb_armed[2] = true; }

    g_can2_stats.tx_ok++;
    mon_push(frame->std_id, hdr.DLC, payload, 1U);
    return true;
}

bool bsp_can2_pop_rx(owt_can_frame_t *out) {
    if (!out) return false;
    uint32_t t = g_can2_rx_tail;
    uint32_t h = g_can2_rx_head;
    if (h == t) return false;
    __DMB();
    *out = g_can2_rx_buf[t & (CAN2_RX_RING_CAP - 1U)];
    __DMB();
    g_can2_rx_tail = t + 1U;
    return true;
}

void bsp_can2_get_stats(owt_can_stats_t *out) {
    if (!out) return;
    bsp_can2_housekeep(bsp_millis());
    *out = g_can2_stats;
}

bool bsp_can1_send(const owt_can_frame_t *frame) {
    if (!frame) return false;
    if (HAL_CAN_GetTxMailboxesFreeLevel(&g_hcan1) == 0U) return false;
    CAN_TxHeaderTypeDef hdr = {0};
    hdr.StdId = frame->std_id & 0x7FFU;
    hdr.IDE   = CAN_ID_STD;
    hdr.RTR   = CAN_RTR_DATA;
    hdr.DLC   = (frame->dlc > 8U) ? 8U : frame->dlc;
    uint32_t mb = 0U;
    uint8_t payload[8];
    memcpy(payload, frame->data, 8U);
    return (HAL_CAN_AddTxMessage(&g_hcan1, &hdr, payload, &mb) == HAL_OK);
}

bool bsp_can1_pop_rx(owt_can_frame_t *out) {
    if (!out) return false;
    uint32_t t = g_can1_rx_tail;
    uint32_t h = g_can1_rx_head;
    if (h == t) return false;
    __DMB();
    *out = g_can1_rx_buf[t & (CAN1_RX_RING_CAP - 1U)];
    __DMB();
    g_can1_rx_tail = t + 1U;
    return true;
}

void bsp_can2_mon_enable(bool en) {
    if (en) {
        g_mon_head = g_mon_tail = 0U;
    }
    g_mon_enabled = en;
}

bool bsp_can2_mon_is_enabled(void) {
    return g_mon_enabled;
}

bool bsp_can2_mon_pop(owt_can_mon_entry_t *out) {
    if (!out) return false;
    uint32_t t = g_mon_tail;
    uint32_t h = g_mon_head;
    if (h == t) return false;
    __DMB();
    *out = g_mon_buf[t & (CAN2_MON_RING_CAP - 1U)];
    __DMB();
    g_mon_tail = t + 1U;
    return true;
}

/* ==================== IRQ Handlers ==================== */
void bsp_can1_rx0_irq_handler(void) {
    while (HAL_CAN_GetRxFifoFillLevel(&g_hcan1, CAN_RX_FIFO0) > 0U) {
        CAN_RxHeaderTypeDef rh;
        uint8_t data[8] = {0};
        if (HAL_CAN_GetRxMessage(&g_hcan1, CAN_RX_FIFO0, &rh, data) != HAL_OK) {
            break;
        }
        if (rh.IDE == CAN_ID_STD) {
            uint32_t h = g_can1_rx_head;
            if ((h - g_can1_rx_tail) < CAN1_RX_RING_CAP) {
                owt_can_frame_t *dst = &g_can1_rx_buf[h & (CAN1_RX_RING_CAP - 1U)];
                dst->std_id = (uint16_t)rh.StdId;
                dst->dlc    = (uint8_t)((rh.DLC > 8U) ? 8U : rh.DLC);
                memcpy(dst->data, data, 8U);
                __DMB();
                g_can1_rx_head = h + 1U;
            }
        }
    }
    /* Clear FIFO0 overrun if any */
    if (CAN1->RF0R & CAN_RF0R_FOVR0) CAN1->RF0R = CAN_RF0R_FOVR0;
}

void bsp_can2_rx1_irq_handler(void) {
    while (HAL_CAN_GetRxFifoFillLevel(&g_hcan2, CAN_RX_FIFO1) > 0U) {
        CAN_RxHeaderTypeDef rh;
        uint8_t data[8] = {0};
        if (HAL_CAN_GetRxMessage(&g_hcan2, CAN_RX_FIFO1, &rh, data) != HAL_OK) {
            break;
        }
        if (rh.IDE == CAN_ID_STD) {
            g_can2_stats.rx_ok++;
            uint32_t h = g_can2_rx_head;
            if ((h - g_can2_rx_tail) < CAN2_RX_RING_CAP) {
                owt_can_frame_t *dst = &g_can2_rx_buf[h & (CAN2_RX_RING_CAP - 1U)];
                dst->std_id = (uint16_t)rh.StdId;
                dst->dlc    = (uint8_t)((rh.DLC > 8U) ? 8U : rh.DLC);
                memcpy(dst->data, data, 8U);
                __DMB();
                g_can2_rx_head = h + 1U;
            } else {
                g_can2_stats.rx_dropped++;
            }
            mon_push((uint16_t)rh.StdId, (uint8_t)rh.DLC, data, 0U);
        }
    }
    if (CAN2->RF1R & CAN_RF1R_FOVR1) CAN2->RF1R = CAN_RF1R_FOVR1;
}

void bsp_can2_sce_irq_handler(void) {
    g_can2_stats.err_irq_count++;
    /* Clear ERRI pending bit in MSR to prevent IRQ storm while offline */
    CAN2->MSR = CAN_MSR_ERRI;
    /* Disable continuous error IRQ while in Bus-Off/Error-Passive; housekeep polls ESR */
    CAN2->IER &= ~(CAN_IER_ERRIE | CAN_IER_EPVIE | CAN_IER_BOFIE);
}
