#include "bsp_flash_ab.h"
#include "board_c63a_hw11.h"
#include "bsp_watchdog_crash.h"
#include <string.h>

static bool flash_read(uint32_t addr, uint8_t *dst, size_t len, void *ctx) {
    (void)ctx;
    if (addr < OWT_FLASH_BANK_A_ADDR ||
        (addr + len) > (OWT_FLASH_BANK_B_ADDR + OWT_FLASH_BANK_SIZE)) {
        return false;
    }
    memcpy(dst, (const void *)addr, len);
    return true;
}

static bool flash_write(uint32_t addr, const uint8_t *src, size_t len, void *ctx) {
    (void)ctx;
    if ((addr & 3U) != 0U || (len & 3U) != 0U) return false;
    if (addr < OWT_FLASH_BANK_A_ADDR ||
        (addr + len) > (OWT_FLASH_BANK_B_ADDR + OWT_FLASH_BANK_SIZE)) {
        return false;
    }

    HAL_FLASH_Unlock();
    __HAL_FLASH_CLEAR_FLAG(FLASH_FLAG_EOP | FLASH_FLAG_OPERR | FLASH_FLAG_WRPERR |
                           FLASH_FLAG_PGAERR | FLASH_FLAG_PGPERR | FLASH_FLAG_PGSERR);

    bool ok = true;
    for (size_t off = 0U; off < len; off += 4U) {
        uint32_t word = 0U;
        memcpy(&word, src + off, 4U);
        if (HAL_FLASH_Program(FLASH_TYPEPROGRAM_WORD, addr + off, word) != HAL_OK) {
            ok = false;
            break;
        }
    }
    HAL_FLASH_Lock();

    if (ok && memcmp((const void *)addr, src, len) != 0) {
        ok = false;
    }
    return ok;
}

static bool flash_erase_sector(uint8_t bank_idx, void *ctx) {
    (void)ctx;
    if (bank_idx > 1U) return false;

    /* STM32F407 128 KB Sector erase takes up to ~2.0s and stalls Flash fetch.
     * Raise IWDG timeout to 4500 ms (>=3.06s even at worst-case 47 kHz LSI) before erasing! */
    bsp_watchdog_set_timeout_ms(4500U);
    bsp_watchdog_feed();

    FLASH_EraseInitTypeDef erase = {0};
    erase.TypeErase    = FLASH_TYPEERASE_SECTORS;
    erase.VoltageRange = FLASH_VOLTAGE_RANGE_3; /* 2.7V - 3.6V, x32 parallelism */
    erase.Sector       = (bank_idx == 0U) ? OWT_FLASH_BANK_A_SECTOR : OWT_FLASH_BANK_B_SECTOR;
    erase.NbSectors    = 1U;

    uint32_t sector_err = 0U;
    HAL_FLASH_Unlock();
    __HAL_FLASH_CLEAR_FLAG(FLASH_FLAG_EOP | FLASH_FLAG_OPERR | FLASH_FLAG_WRPERR |
                           FLASH_FLAG_PGAERR | FLASH_FLAG_PGPERR | FLASH_FLAG_PGSERR);
    HAL_StatusTypeDef st = HAL_FLASHEx_Erase(&erase, &sector_err);
    HAL_FLASH_Lock();

    /* Feed & restore crisp 1000 ms runtime watchdog */
    bsp_watchdog_feed();
    bsp_watchdog_set_timeout_ms(1000U);
    return (st == HAL_OK && sector_err == 0xFFFFFFFFUL);
}

static const owt_flash_io_t g_flash_ab_io = {
    .read         = flash_read,
    .write        = flash_write,
    .erase_sector = flash_erase_sector,
    .ctx          = NULL,
    .bank_addr    = {OWT_FLASH_BANK_A_ADDR, OWT_FLASH_BANK_B_ADDR},
    .bank_size    = OWT_FLASH_BANK_SIZE
};

const owt_flash_io_t *bsp_flash_ab_io(void) {
    return &g_flash_ab_io;
}
