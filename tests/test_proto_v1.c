#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "proto_v1_c63a.h"

int main(void) {
    /* 1. Exact LINKv2 cross-platform vectors (TX_ZERO, TX_A, TX_B) */
    uint8_t tx[11];
    const uint8_t exp_zero[11] = {0x7B,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x7B,0x7D};
    const uint8_t exp_a[11]    = {0x7B,0x00,0x00,0x00,0x64,0x00,0x00,0xFF,0x38,0xD8,0x7D};
    const uint8_t exp_b[11]    = {0x7B,0x00,0x00,0xFF,0x9C,0x00,0x00,0x00,0xC8,0xD0,0x7D};

    owt_v1_encode_vel_cmd(0, 0, 0, tx);
    assert(memcmp(tx, exp_zero, 11) == 0);
    owt_v1_encode_vel_cmd(100, 0, -200, tx);
    assert(memcmp(tx, exp_a, 11) == 0);
    owt_v1_encode_vel_cmd(-100, 0, 200, tx);
    assert(memcmp(tx, exp_b, 11) == 0);

    /* 2. Exact LINKv2 RX_A & RX_FLAG vectors */
    uint8_t fb_raw[24];
    owt_v1_feedback_t fb = {0};
    fb.flag_stop = 0; fb.vx_mm_s = 100; fb.vy_mm_s = 0; fb.wz_mrad_s = -200;
    fb.accel_z_raw = 16384; fb.gyro_z_raw = -1000; fb.voltage_mv = 24000;
    const uint8_t exp_rx_a[24] = {
        0x7B,0x00, 0x00,0x64, 0x00,0x00, 0xFF,0x38,
        0x00,0x00, 0x00,0x00, 0x40,0x00,
        0x00,0x00, 0x00,0x00, 0xFC,0x18,
        0x5D,0xC0, 0xE1, 0x7D
    };
    owt_v1_encode_feedback(&fb, fb_raw);
    assert(memcmp(fb_raw, exp_rx_a, 24) == 0);

    memset(&fb, 0, sizeof(fb));
    fb.flag_stop = 1; fb.accel_z_raw = 16384; fb.voltage_mv = 24000;
    const uint8_t exp_rx_flag[24] = {
        0x7B,0x01, 0x00,0x00, 0x00,0x00, 0x00,0x00,
        0x00,0x00, 0x00,0x00, 0x40,0x00,
        0x00,0x00, 0x00,0x00, 0x00,0x00,
        0x5D,0xC0, 0xA7, 0x7D
    };
    owt_v1_encode_feedback(&fb, fb_raw);
    assert(memcmp(fb_raw, exp_rx_flag, 24) == 0);

    /* 3. Stream parser: garbage + false 0x7B + glued TX_A + TX_B + RGB 0x04 + IP 0xFF */
    owt_v1_parser_t p;
    owt_v1_parser_init(&p);
    owt_v1_cmd_t cmd;

    const uint8_t noise[] = {0x11, 0x22, 0x7B, 0x99, 0x88};
    for (size_t i = 0; i < sizeof(noise); i++) {
        assert(!owt_v1_parser_feed(&p, noise[i], &cmd));
    }

    int got_a = 0, got_b = 0;
    for (size_t i = 0; i < 11; i++) {
        if (owt_v1_parser_feed(&p, exp_a[i], &cmd)) {
            assert(cmd.type == OWT_V1_CMD_VEL);
            assert(cmd.vx_mm_s == 100 && cmd.wz_mrad_s == -200);
            got_a++;
        }
    }
    for (size_t i = 0; i < 11; i++) {
        if (owt_v1_parser_feed(&p, exp_b[i], &cmd)) {
            assert(cmd.type == OWT_V1_CMD_VEL);
            assert(cmd.vx_mm_s == -100 && cmd.wz_mrad_s == 200);
            got_b++;
        }
    }
    assert(got_a == 1 && got_b == 1);

    /* RGB 0x04 frame (must decode as OWT_V1_CMD_RGB, not VEL!) */
    uint8_t rgb[11] = {0x7B, 0x04, 0x01, 0x10, 0x80, 0xFF, 0x00, 0x00, 0x00, 0x00, 0x7D};
    uint8_t bcc = 0; for (int i = 0; i < 9; i++) bcc ^= rgb[i];
    rgb[9] = bcc;
    int got_rgb = 0;
    for (size_t i = 0; i < 11; i++) {
        if (owt_v1_parser_feed(&p, rgb[i], &cmd)) {
            assert(cmd.type == OWT_V1_CMD_RGB);
            assert(cmd.rgb_enable == 1 && cmd.rgb_r == 0x10 && cmd.rgb_g == 0x80 && cmd.rgb_b == 0xFF);
            got_rgb++;
        }
    }
    assert(got_rgb == 1);

    /* IP 0xFF frame */
    uint8_t ipf[11] = {0x7B, 0xFF, 0x00, 192, 168, 31, 129, 0, 0, 0, 0x7D};
    bcc = 0; for (int i = 0; i < 9; i++) bcc ^= ipf[i];
    ipf[9] = bcc;
    int got_ip = 0;
    for (size_t i = 0; i < 11; i++) {
        if (owt_v1_parser_feed(&p, ipf[i], &cmd)) {
            assert(cmd.type == OWT_V1_CMD_IP);
            assert(cmd.ip[0] == 192 && cmd.ip[1] == 168 && cmd.ip[2] == 31 && cmd.ip[3] == 129);
            got_ip++;
        }
    }
    assert(got_ip == 1);

    printf("test_proto_v1 PASS\n");
    return 0;
}
