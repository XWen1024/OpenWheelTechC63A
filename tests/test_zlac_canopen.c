#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "zlac_canopen.h"

typedef struct {
    owt_zlac_t *z;
    uint32_t now_ms;
    bool abort_rpdo;
    bool saw_eeprom_write;
    int  vel_cmd_count;
    uint32_t last_vel_packed;
} mock_bus_t;

static bool mock_tx(const owt_can_frame_t *f, void *ctx) {
    mock_bus_t *b = (mock_bus_t *)ctx;
    if (f->std_id == 0x201U) {
        /* RPDO0 velocity frame */
        b->vel_cmd_count++;
        b->last_vel_packed = (uint32_t)f->data[0] | ((uint32_t)f->data[1] << 8) |
                             ((uint32_t)f->data[2] << 16) | ((uint32_t)f->data[3] << 24);
        return true;
    }
    if (f->std_id != 0x601U) return true;

    uint8_t cmd = f->data[0];
    uint16_t idx = (uint16_t)f->data[1] | ((uint16_t)f->data[2] << 8);
    uint8_t sub = f->data[3];

    if (idx == 0x2010U && cmd != 0x40U) {
        b->saw_eeprom_write = true;
    }
    if (idx == 0x60FFU && sub == 3U && cmd == 0x23U) {
        b->vel_cmd_count++;
        b->last_vel_packed = (uint32_t)f->data[4] | ((uint32_t)f->data[5] << 8) |
                             ((uint32_t)f->data[6] << 16) | ((uint32_t)f->data[7] << 24);
    }

    owt_can_frame_t rx = {.std_id = 0x581U, .dlc = 8U};
    rx.data[1] = f->data[1]; rx.data[2] = f->data[2]; rx.data[3] = sub;

    if (b->abort_rpdo && (idx == 0x1400U || idx == 0x1600U)) {
        rx.data[0] = 0x80U;
        rx.data[4] = 0x00; rx.data[5] = 0x00; rx.data[6] = 0x02; rx.data[7] = 0x06;
    } else if (cmd == 0x40U) {
        rx.data[0] = 0x43U;
        uint32_t v = 0;
        if (idx == 0x2031U) v = 25603U;
        else if (idx == 0x200FU) v = 1U;
        else if (idx == 0x6060U) v = 3U;
        else if (idx == 0x2008U) v = 560U;
        else if (idx == 0x2014U) v = 100U;
        else if (idx == 0x2015U) v = 300U;
        else if (idx == 0x200CU) v = 15U;
        else if (idx == 0x200EU) v = 1024U;
        else if (idx == 0x2035U) v = 2558U;
        else if (idx == 0x6041U) v = 0x14271427UL;
        rx.data[4] = (uint8_t)(v & 0xFFU);
        rx.data[5] = (uint8_t)((v >> 8) & 0xFFU);
        rx.data[6] = (uint8_t)((v >> 16) & 0xFFU);
        rx.data[7] = (uint8_t)((v >> 24) & 0xFFU);
    } else {
        rx.data[0] = 0x60U;
    }
    owt_zlac_on_can_rx(b->z, &rx, b->now_ms);
    return true;
}

static void run_scenario(bool abort_rpdo) {
    owt_params_t p;
    owt_params_set_defaults(&p);
    owt_zlac_t z;
    mock_bus_t bus = {.z = &z, .abort_rpdo = abort_rpdo};
    owt_zlac_init(&z, 1U, mock_tx, &bus);

    /* Pack check matching live COM8 verified value */
    assert(owt_zlac_pack_rpm(30, -30) == 0xFFE2001EUL);

    for (uint32_t t = 500; t <= 1200; t += 10) {
        bus.now_ms = t;
        owt_zlac_tick(&z, &p, t, true, 30, -30);
    }
    assert(z.telem.online && z.telem.ready && z.telem.enabled);
    assert(z.telem.fw_version == 25603U);
    assert(!bus.saw_eeprom_write); /* NEVER auto-write 0x2010! */
    assert(z.telem.rpdo_active == !abort_rpdo);
    assert(bus.vel_cmd_count > 0 && bus.last_vel_packed == 0xFFE2001EUL);

    /* Inject TPDO0 speed then simulate disconnect (>1500ms) -> cached velocity MUST zero! */
    owt_can_frame_t tpdo = {.std_id = 0x190U, .dlc = 8U, .data = {0x2C,0x01,0,0, 0xD4,0xFE,0xFF,0xFF}};
    owt_zlac_on_can_rx(&z, &tpdo, 1210);
    assert(z.telem.act_vel_l_01rpm == 300 && z.telem.act_vel_r_01rpm == -300);

    bus.now_ms = 3000;
    owt_zlac_tick(&z, &p, 3000, true, 0, 0);
    assert(!z.telem.online && z.telem.act_vel_l_01rpm == 0 && z.telem.act_vel_r_01rpm == 0);
}

int main(void) {
    run_scenario(false); /* RPDO fast path */
    run_scenario(true);  /* Automatic SDO fallback when RPDO Aborts */
    printf("test_zlac_canopen PASS\n");
    return 0;
}
