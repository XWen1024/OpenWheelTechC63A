#include <assert.h>
#include <stdio.h>
#include <string.h>
#include <math.h>
#include "param_store.h"

#define MOCK_BANK_SZ 2048U
typedef struct {
    uint8_t bank[2][MOCK_BANK_SZ];
    int erase_count[2];
} mock_flash_t;

static bool mf_read(uint32_t addr, uint8_t *dst, size_t len, void *ctx) {
    mock_flash_t *m = (mock_flash_t *)ctx;
    uint8_t b = (addr >= MOCK_BANK_SZ) ? 1U : 0U;
    uint32_t off = addr - (uint32_t)b * MOCK_BANK_SZ;
    if (off + len > MOCK_BANK_SZ) return false;
    memcpy(dst, &m->bank[b][off], len);
    return true;
}
static bool mf_write(uint32_t addr, const uint8_t *src, size_t len, void *ctx) {
    mock_flash_t *m = (mock_flash_t *)ctx;
    uint8_t b = (addr >= MOCK_BANK_SZ) ? 1U : 0U;
    uint32_t off = addr - (uint32_t)b * MOCK_BANK_SZ;
    if (off + len > MOCK_BANK_SZ) return false;
    /* NOR flash rule: can only clear 1->0 bits */
    for (size_t i = 0; i < len; i++) {
        m->bank[b][off + i] &= src[i];
    }
    return true;
}
static bool mf_erase(uint8_t bank_idx, void *ctx) {
    mock_flash_t *m = (mock_flash_t *)ctx;
    memset(m->bank[bank_idx], 0xFF, MOCK_BANK_SZ);
    m->erase_count[bank_idx]++;
    return true;
}

int main(void) {
    mock_flash_t mf;
    memset(&mf, 0xFF, sizeof(mf));
    mf.erase_count[0] = 0; mf.erase_count[1] = 0;

    owt_flash_io_t io = {
        .read = mf_read, .write = mf_write, .erase_sector = mf_erase,
        .ctx = &mf, .bank_addr = {0U, MOCK_BANK_SZ}, .bank_size = MOCK_BANK_SZ
    };

    owt_param_store_t st;
    owt_param_store_init(&st, &io);
    assert(!st.loaded_from_flash);
    assert(st.current.battery_chem == OWT_BATT_LIFEPO4_8S);
    assert(st.current.estop_active_level == 1U);

    /* Named CLI set/get + validation */
    assert(owt_param_set_by_name(&st.current, "max_vx_mps", "2.0"));
    assert(!owt_param_set_by_name(&st.current, "max_vx_mps", "99.0")); /* out of range rejected */
    assert(!owt_param_set_by_name(&st.current, "nonexistent", "1"));
    char buf[32];
    assert(owt_param_format_by_name(&st.current, "max_vx_mps", buf, sizeof(buf)) > 0);

    /* Append 20 saves -> forces A->B bank rotation without losing latest record! */
    for (int i = 1; i <= 20; i++) {
        st.current.host_timeout_ms = (uint16_t)(200 + i * 10);
        assert(owt_param_store_save(&st, &io));
    }
    assert(mf.erase_count[0] + mf.erase_count[1] >= 2);

    /* Corrupt trailing bytes (simulate power loss mid-write) -> reload must recover seq 20 */
    if (st.next_write_offset + 8U <= MOCK_BANK_SZ) {
        mf.bank[st.active_bank][st.next_write_offset] = 0x50;
        mf.bank[st.active_bank][st.next_write_offset + 1] = 0x54;
    }

    owt_param_store_t st2;
    owt_param_store_init(&st2, &io);
    assert(st2.loaded_from_flash);
    assert(st2.active_seq == 20U);
    assert(st2.current.host_timeout_ms == 400U);
    assert(fabsf(st2.current.max_vx_mps - 2.0f) < 1e-4f);

    printf("test_param_store PASS\n");
    return 0;
}
