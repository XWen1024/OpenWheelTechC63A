#ifndef OWT_BSP_WATCHDOG_CRASH_H
#define OWT_BSP_WATCHDOG_CRASH_H

#include <stdint.h>
#include <stdbool.h>

#define OWT_CRASH_MAGIC 0xDEADC63AUL

typedef struct {
    uint32_t magic;
    uint32_t fault_count;
    uint32_t r0, r1, r2, r3, r12, lr, pc, psr;
    uint32_t cfsr, hfsr, dfsr, afsr, mmfar, bfar, exc_lr;
    uint32_t uptime_ms;
} owt_crash_record_t;

typedef enum {
    OWT_RESET_UNKNOWN = 0,
    OWT_RESET_POR,
    OWT_RESET_PIN,
    OWT_RESET_SW,
    OWT_RESET_IWDG,
    OWT_RESET_WWDG,
    OWT_RESET_BOR
} owt_reset_reason_t;

void bsp_watchdog_crash_init(void);
void bsp_watchdog_start(uint32_t timeout_ms);
void bsp_watchdog_set_timeout_ms(uint32_t timeout_ms);
void bsp_watchdog_feed(void);

owt_reset_reason_t bsp_reset_reason(void);
const char        *bsp_reset_reason_str(owt_reset_reason_t r);
const owt_crash_record_t *bsp_crash_get(void);
void bsp_crash_clear(void);

/* Safe soft-reset into ROM System Memory Bootloader (0x1FFF0000) with IWDG OFF */
void bsp_request_bootloader(void);
void bsp_request_reboot(void);

#endif /* OWT_BSP_WATCHDOG_CRASH_H */
