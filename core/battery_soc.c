#include "battery_soc.h"
#include <string.h>
#include <math.h>

typedef struct {
    uint16_t mv;
    uint8_t  soc;
} ocv_pt_t;

/* 8S LiFePO4 (24V nominal 25.6V pack, 20-30Ah): realistic resting/working plateau */
static const ocv_pt_t k_lifepo4_8s[] = {
    {22400U,   0U}, /* 2.80 V/cell */
    {24000U,   6U}, /* 3.00 V/cell */
    {24800U,  15U}, /* 3.10 V/cell */
    {25300U,  28U}, /* 3.16 V/cell */
    {25600U,  40U}, /* 3.20 V/cell */
    {26000U,  55U}, /* 3.25 V/cell */
    {26400U,  68U}, /* 3.30 V/cell */
    {26600U,  84U}, /* 3.325 V/cell */
    {26800U,  95U}, /* 3.35 V/cell */
    {28400U, 100U}, /* 3.55 V/cell */
};

/* 7S Li-ion (25.9V nominal) */
static const ocv_pt_t k_liion_7s[] = {
    {21000U,   0U},
    {23100U,  10U},
    {24500U,  25U},
    {25900U,  50U},
    {27300U,  75U},
    {28400U,  90U},
    {29400U, 100U},
};

/* 6S LiPo (22.2V nominal) */
static const ocv_pt_t k_lipo_6s[] = {
    {19800U,   0U},
    {21600U,  15U},
    {22200U,  35U},
    {22800U,  55U},
    {23700U,  75U},
    {24600U,  90U},
    {25200U, 100U},
};

static uint8_t interp_lut(const ocv_pt_t *lut, size_t n, uint16_t mv) {
    if (mv <= lut[0].mv) return lut[0].soc;
    if (mv >= lut[n - 1U].mv) return lut[n - 1U].soc;
    for (size_t i = 0; i + 1U < n; i++) {
        if (mv >= lut[i].mv && mv <= lut[i + 1U].mv) {
            uint32_t dv = (uint32_t)(lut[i + 1U].mv - lut[i].mv);
            if (dv == 0U) return lut[i].soc;
            uint32_t num = (uint32_t)(mv - lut[i].mv) * (uint32_t)(lut[i + 1U].soc - lut[i].soc);
            return (uint8_t)(lut[i].soc + (num / dv));
        }
    }
    return 0U;
}

uint8_t owt_battery_ocv_to_soc(owt_battery_chem_t chem, uint16_t ocv_mv) {
    switch (chem) {
        case OWT_BATT_LIION_7S:
            return interp_lut(k_liion_7s, sizeof(k_liion_7s) / sizeof(k_liion_7s[0]), ocv_mv);
        case OWT_BATT_LIPO_6S:
            return interp_lut(k_lipo_6s, sizeof(k_lipo_6s) / sizeof(k_lipo_6s[0]), ocv_mv);
        case OWT_BATT_LIFEPO4_8S:
        default:
            return interp_lut(k_lifepo4_8s, sizeof(k_lifepo4_8s) / sizeof(k_lifepo4_8s[0]), ocv_mv);
    }
}

void owt_battery_init(owt_battery_t *b) {
    memset(b, 0, sizeof(*b));
}

void owt_battery_update(owt_battery_t *b, const owt_params_t *p,
                        uint16_t adc_mv, uint16_t zlac_bus_mv,
                        float total_current_a, uint32_t dt_ms) {
    if (!b || !p) return;
    if (!isfinite(total_current_a) || total_current_a < 0.0f) total_current_a = 0.0f;

    b->adc_mv = adc_mv;
    /* Prefer ZLAC direct bus sense when valid (>5V), else calibrated board ADC */
    uint16_t ref_mv = (zlac_bus_mv >= 5000U) ? zlac_bus_mv : adc_mv;
    b->bus_mv = ref_mv;
    b->total_current_a = total_current_a;

    float v_v = (float)ref_mv * 0.001f;
    b->power_w = v_v * total_current_a;
    if (b->power_w > b->peak_power_w) {
        b->peak_power_w = b->power_w;
    }

    if (dt_ms > 0U && dt_ms <= 2000U) {
        float dt_h = (float)dt_ms / 3600000.0f;
        b->session_mwh += (b->power_w * 1000.0f) * dt_h;
        b->session_mah += (total_current_a * 1000.0f) * dt_h;
    }

    /* Load IR compensation for SoC stability under acceleration */
    float ir_comp_mv = total_current_a * (float)p->batt_ir_mohm;
    if (ir_comp_mv > 2000.0f) ir_comp_mv = 2000.0f;
    uint32_t ocv = (uint32_t)ref_mv + (uint32_t)ir_comp_mv;
    if (ocv > 60000U) ocv = 60000U;
    b->ocv_comp_mv = (uint16_t)ocv;

    /* Smooth SoC with gentle IIR after initial snap */
    uint8_t inst_soc = (ref_mv < 5000U) ? 0U
        : owt_battery_ocv_to_soc((owt_battery_chem_t)p->battery_chem, b->ocv_comp_mv);
    if (!b->initialized) {
        b->soc_pct = inst_soc;
        b->initialized = true;
    } else {
        int32_t diff = (int32_t)inst_soc - (int32_t)b->soc_pct;
        if (diff >= 2) b->soc_pct++;
        else if (diff <= -2) b->soc_pct--;
        else b->soc_pct = inst_soc;
    }

    /* Ignore low-voltage alarm when running USB-only (< 10 V = main battery switch OFF) */
    if (ref_mv < 10000U) {
        b->low_warn = false;
        b->low_cutoff = false;
        b->cutoff_hold_ms = 0U;
        return;
    }

    /* Two-stage hysteresis warning & cutoff */
    if (!b->low_warn && ref_mv <= p->batt_warn_mv) {
        b->low_warn = true;
    } else if (b->low_warn && ref_mv >= (uint16_t)(p->batt_warn_mv + 500U)) {
        b->low_warn = false;
    }

    if (ref_mv <= p->batt_cutoff_mv) {
        b->cutoff_hold_ms += dt_ms;
        if (b->cutoff_hold_ms >= 3000U) {
            b->low_cutoff = true;
        }
    } else {
        b->cutoff_hold_ms = 0U;
        if (b->low_cutoff && ref_mv >= (uint16_t)(p->batt_cutoff_mv + 800U)) {
            b->low_cutoff = false;
        }
    }
}
