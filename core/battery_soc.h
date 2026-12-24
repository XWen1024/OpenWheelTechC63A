#ifndef OWT_BATTERY_SOC_H
#define OWT_BATTERY_SOC_H

#include <stdint.h>
#include <stdbool.h>
#include "param_store.h"

typedef struct {
    uint16_t adc_mv;
    uint16_t bus_mv;          /* ZLAC 0x2035 if online, else adc_mv */
    uint16_t ocv_comp_mv;     /* IR-compensated open-circuit voltage estimate */
    float    total_current_a;
    float    power_w;
    float    peak_power_w;
    float    session_mwh;
    float    session_mah;
    uint8_t  soc_pct;         /* 0..100 */
    bool     low_warn;
    bool     low_cutoff;
    uint32_t cutoff_hold_ms;
    bool     initialized;
} owt_battery_t;

void owt_battery_init(owt_battery_t *b);

/* Update at fixed interval (e.g., 10 Hz / 100 ms) */
void owt_battery_update(owt_battery_t *b, const owt_params_t *p,
                        uint16_t adc_mv, uint16_t zlac_bus_mv,
                        float total_current_a, uint32_t dt_ms);

uint8_t owt_battery_ocv_to_soc(owt_battery_chem_t chem, uint16_t ocv_mv);

#endif /* OWT_BATTERY_SOC_H */
