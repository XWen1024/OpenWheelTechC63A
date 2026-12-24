#ifndef OWT_BSP_CAN_H
#define OWT_BSP_CAN_H

#include <stdint.h>
#include <stdbool.h>
#include "zlac_canopen.h"

typedef struct {
    uint32_t tx_ok;
    uint32_t tx_fail;
    uint32_t tx_aborted;
    uint32_t rx_ok;
    uint32_t rx_dropped;
    uint32_t err_irq_count;
    uint8_t  tec;
    uint8_t  rec;
    bool     bus_off;
    bool     err_passive;
    bool     std_timing;
} owt_can_stats_t;

typedef struct {
    uint32_t ts_ms;
    uint16_t std_id;
    uint8_t  dlc;
    uint8_t  is_tx; /* 1 = TX, 0 = RX */
    uint8_t  data[8];
} owt_can_mon_entry_t;

bool bsp_can_init(bool use_std_timing);
bool bsp_can2_reinit(bool use_std_timing);

bool bsp_can2_send(const owt_can_frame_t *frame);
bool bsp_can2_pop_rx(owt_can_frame_t *out);
void bsp_can2_housekeep(uint32_t now_ms);
void bsp_can2_get_stats(owt_can_stats_t *out);

bool bsp_can1_send(const owt_can_frame_t *frame);
bool bsp_can1_pop_rx(owt_can_frame_t *out);

/* Live CAN2 bus sniffer for CLI `can_mon` */
void bsp_can2_mon_enable(bool en);
bool bsp_can2_mon_is_enabled(void);
bool bsp_can2_mon_pop(owt_can_mon_entry_t *out);

/* IRQ hooks called from stm32f4xx_it.c */
void bsp_can1_rx0_irq_handler(void);
void bsp_can2_rx1_irq_handler(void);
void bsp_can2_sce_irq_handler(void);

#endif /* OWT_BSP_CAN_H */
