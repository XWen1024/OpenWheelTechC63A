#include <assert.h>
#include <stdio.h>
#include <math.h>
#include "ahrs_mahony.h"
#include "battery_soc.h"

int main(void) {
    /* 1. Mahony AHRS NaN immunity & 45-degree tilt accuracy */
    owt_ahrs_t a;
    owt_ahrs_init(&a);
    owt_ahrs_update(&a, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.005f);
    assert(isfinite(a.q0) && isfinite(a.tilt_deg));
    owt_ahrs_update(&a, NAN, 0.0f, 9.8f, 0.0f, 0.0f, 0.0f, 0.005f);
    assert(isfinite(a.q0));

    float g45 = 9.80665f * 0.70710678f;
    for (int i = 0; i < 2000; i++) {
        owt_ahrs_update(&a, g45, 0.0f, g45, 0.0f, 0.0f, 0.0f, 0.005f);
    }
    assert(fabsf(a.tilt_deg - 45.0f) < 2.0f);

    /* 2. 8S LiFePO4 Battery SoC, IR compensation, hysteresis & Wh meter */
    owt_params_t p;
    owt_params_set_defaults(&p);
    owt_battery_t b;
    owt_battery_init(&b);

    /* USB-only (0V) must not trigger low-voltage cutoff */
    owt_battery_update(&b, &p, 0, 0, 0.0f, 100);
    assert(!b.low_warn && !b.low_cutoff);

    /* Resting 8S LiFePO4 at 26.40V -> ~65% SoC */
    owt_battery_init(&b);
    owt_battery_update(&b, &p, 26440, 26400, 0.0f, 100);
    assert(b.soc_pct >= 60 && b.soc_pct <= 70);
    assert(!b.low_warn && !b.low_cutoff);

    /* 10A load at 25.5V -> 255W, IR comp lifts OCV by 450mV -> 25.95V */
    owt_battery_update(&b, &p, 26000, 25500, 10.0f, 1000);
    assert(fabsf(b.power_w - 255.0f) < 1.0f);
    assert(b.ocv_comp_mv == 25950U);
    assert(b.session_mwh > 70.0f);

    /* Low-voltage cutoff requires 3000ms sustained <= 22.4V */
    for (int i = 0; i < 25; i++) {
        owt_battery_update(&b, &p, 22000, 22000, 1.0f, 100);
    }
    assert(b.low_warn && !b.low_cutoff);
    for (int i = 0; i < 10; i++) {
        owt_battery_update(&b, &p, 22000, 22000, 1.0f, 100);
    }
    assert(b.low_cutoff);

    printf("test_ahrs_battery PASS\n");
    return 0;
}
