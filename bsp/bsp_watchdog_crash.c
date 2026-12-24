#include "bsp_watchdog_crash.h"
#include "board_c63a_hw11.h"
#include "owt_config.h"
#include <string.h>

/* Preserved across NVIC_SystemReset() & IWDG reset */
static OWT_NOINIT volatile uint32_t g_boot_magic;
static OWT_NOINIT owt_crash_record_t g_crash_noinit;

static owt_reset_reason_t g_reset_reason = OWT_RESET_UNKNOWN;
static bool g_iwdg_started = false;

/* Called from startup_stm32f407vetx.s Reset_Handler BEFORE SystemInit & BEFORE IWDG! */
void owt_early_bootloader_check(void) {
    /* Also check RTC->BKP19R in case RAM was partially disturbed */
    RCC->APB1ENR |= RCC_APB1ENR_PWREN;
    PWR->CR |= PWR_CR_DBP;
    bool jump = (g_boot_magic == OWT_FW_MAGIC_BOOTLOADER) ||
                (RTC->BKP19R == OWT_FW_MAGIC_BOOTLOADER);
    if (!jump) {
        return;
    }

    /* Clear magic before jumping so subsequent resets boot normally */
    g_boot_magic = 0U;
    RTC->BKP19R  = 0U;

    /* Remap System Memory (0x1FFF0000) to 0x00000000 and jump with clean MSP */
    __disable_irq();
    RCC->APB2ENR |= RCC_APB2ENR_SYSCFGEN;
    SYSCFG->MEMRMP = 0x01U;

    uint32_t boot_sp = *(volatile uint32_t *)0x1FFF0000UL;
    uint32_t boot_pc = *(volatile uint32_t *)0x1FFF0004UL;
    __set_MSP(boot_sp);
    __enable_irq();
    ((void (*)(void))boot_pc)();
    while (1) { __NOP(); }
}

void bsp_watchdog_crash_init(void) {
    /* 1. Capture hardware reset cause before clearing RCC->CSR flags */
    uint32_t csr = RCC->CSR;
    if (csr & RCC_CSR_IWDGRSTF)      g_reset_reason = OWT_RESET_IWDG;
    else if (csr & RCC_CSR_WWDGRSTF) g_reset_reason = OWT_RESET_WWDG;
    else if (csr & RCC_CSR_SFTRSTF)  g_reset_reason = OWT_RESET_SW;
    else if (csr & RCC_CSR_BORRSTF)  g_reset_reason = OWT_RESET_BOR;
    else if (csr & RCC_CSR_PORRSTF)  g_reset_reason = OWT_RESET_POR;
    else if (csr & RCC_CSR_PINRSTF)  g_reset_reason = OWT_RESET_PIN;
    else                             g_reset_reason = OWT_RESET_UNKNOWN;
    RCC->CSR |= RCC_CSR_RMVF;

    /* 2. Unlock Backup Domain & enable Backup SRAM ONCE at boot (prevents HardFault BusFault!) */
    __HAL_RCC_PWR_CLK_ENABLE();
    PWR->CR |= PWR_CR_DBP;
    __HAL_RCC_BKPSRAM_CLK_ENABLE();
    PWR->CSR |= PWR_CSR_BRE;

    /* Validate noinit crash record on cold POR/BOR */
    if (g_reset_reason == OWT_RESET_POR || g_reset_reason == OWT_RESET_BOR) {
        if (g_crash_noinit.magic != OWT_CRASH_MAGIC) {
            memset(&g_crash_noinit, 0, sizeof(g_crash_noinit));
        }
    }

    /* Enable separate BusFault / UsageFault / MemManage exceptions */
    SCB->SHCSR |= SCB_SHCSR_BUSFAULTENA_Msk | SCB_SHCSR_USGFAULTENA_Msk | SCB_SHCSR_MEMFAULTENA_Msk;
}

static void iwdg_wait_ready(void) {
    uint32_t guard = 200000U;
    while (((IWDG->SR & (IWDG_SR_PVU | IWDG_SR_RVU)) != 0U) && (guard-- > 0U)) {
        __NOP();
    }
}

void bsp_watchdog_set_timeout_ms(uint32_t timeout_ms) {
    /* LSI nominal 32 kHz (worst-case 47 kHz per DS8626):
     * Use PR=4 (/64) -> 500 Hz nominal (2 ms/tick), max RLR=4095 (~8.19s nominal, ~5.58s @ 47kHz) */
    if (timeout_ms < 200U) timeout_ms = 200U;
    if (timeout_ms > 8000U) timeout_ms = 8000U;
    uint32_t rlr = (timeout_ms + 1U) / 2U;
    if (rlr > 4095U) rlr = 4095U;

    iwdg_wait_ready();
    IWDG->KR  = 0x5555U;
    IWDG->PR  = 4U; /* /64 prescaler */
    IWDG->RLR = rlr;
    iwdg_wait_ready();
    IWDG->KR  = 0xAAAAU;
}

void bsp_watchdog_start(uint32_t timeout_ms) {
    bsp_watchdog_set_timeout_ms(timeout_ms);
    IWDG->KR = 0xCCCCU; /* Start IWDG */
    g_iwdg_started = true;
}

void bsp_watchdog_feed(void) {
    if (g_iwdg_started) {
        IWDG->KR = 0xAAAAU;
    }
}

owt_reset_reason_t bsp_reset_reason(void) {
    return g_reset_reason;
}

const char *bsp_reset_reason_str(owt_reset_reason_t r) {
    switch (r) {
        case OWT_RESET_POR:  return "POR";
        case OWT_RESET_PIN:  return "PIN";
        case OWT_RESET_SW:   return "SW";
        case OWT_RESET_IWDG: return "IWDG";
        case OWT_RESET_WWDG: return "WWDG";
        case OWT_RESET_BOR:  return "BOR";
        default:             return "UNK";
    }
}

const owt_crash_record_t *bsp_crash_get(void) {
    return (g_crash_noinit.magic == OWT_CRASH_MAGIC) ? &g_crash_noinit : NULL;
}

void bsp_crash_clear(void) {
    memset(&g_crash_noinit, 0, sizeof(g_crash_noinit));
    volatile owt_crash_record_t *bkp = (volatile owt_crash_record_t *)BKPSRAM_BASE;
    bkp->magic = 0U;
}

/* Called from assembly HardFault_Handler trampoline */
void owt_hardfault_capture_c(uint32_t *sf, uint32_t exc_lr) {
    g_crash_noinit.magic       = OWT_CRASH_MAGIC;
    g_crash_noinit.fault_count = g_crash_noinit.fault_count + 1U;
    g_crash_noinit.r0          = sf[0];
    g_crash_noinit.r1          = sf[1];
    g_crash_noinit.r2          = sf[2];
    g_crash_noinit.r3          = sf[3];
    g_crash_noinit.r12         = sf[4];
    g_crash_noinit.lr          = sf[5];
    g_crash_noinit.pc          = sf[6];
    g_crash_noinit.psr         = sf[7];
    g_crash_noinit.cfsr        = SCB->CFSR;
    g_crash_noinit.hfsr        = SCB->HFSR;
    g_crash_noinit.dfsr        = SCB->DFSR;
    g_crash_noinit.afsr        = SCB->AFSR;
    g_crash_noinit.mmfar       = SCB->MMFAR;
    g_crash_noinit.bfar        = SCB->BFAR;
    g_crash_noinit.exc_lr      = exc_lr;
    g_crash_noinit.uptime_ms   = HAL_GetTick();

    /* Mirror into already-unlocked BKPSRAM (safe, zero Flash erase in ISR!) */
    memcpy((void *)BKPSRAM_BASE, &g_crash_noinit, sizeof(g_crash_noinit));
    __DSB();
    NVIC_SystemReset();
    while (1) { __NOP(); }
}

void bsp_request_bootloader(void) {
    __disable_irq();
    g_boot_magic = OWT_FW_MAGIC_BOOTLOADER;
    RTC->BKP19R  = OWT_FW_MAGIC_BOOTLOADER;
    __DSB();
    NVIC_SystemReset();
    while (1) { __NOP(); }
}

void bsp_request_reboot(void) {
    __disable_irq();
    g_boot_magic = 0U;
    RTC->BKP19R  = 0U;
    __DSB();
    NVIC_SystemReset();
    while (1) { __NOP(); }
}
