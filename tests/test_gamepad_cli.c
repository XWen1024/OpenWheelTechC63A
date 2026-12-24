#include <assert.h>
#include <stdio.h>
#include <string.h>
#include <math.h>
#include "gamepad_parser.h"
#include "cli_engine.h"

static char g_cli_out[512];
static size_t g_cli_len = 0;
static void test_write(const char *s, size_t n, void *ctx) {
    (void)ctx;
    if (g_cli_len + n < sizeof(g_cli_out)) {
        memcpy(g_cli_out + g_cli_len, s, n);
        g_cli_len += n;
        g_cli_out[g_cli_len] = '\0';
    }
}
static int cmd_ping(int argc, char **argv, owt_cli_write_fn wf, void *wc, void *uc) {
    (void)uc;
    owt_cli_printf(wf, wc, "PONG argc=%d arg1=%s\n", argc, (argc > 1) ? argv[1] : "");
    return 0;
}

int main(void) {
    owt_params_t p;
    owt_params_set_defaults(&p);
    owt_gamepad_state_t g;
    owt_gamepad_init(&g);

    /* 1. XInput wired packet: LB held (0x0100), LY = +32767 (full forward) */
    uint8_t xinput[20] = {0};
    xinput[0] = 0x00; xinput[1] = 0x14;
    xinput[2] = 0x00; xinput[3] = 0x01; /* LB = bit 8 */
    xinput[8] = 0xFF; xinput[9] = 0x7F; /* LY = +32767 */
    assert(owt_gamepad_decode_xinput(&g, xinput, sizeof(xinput), 1000));
    owt_gamepad_compute_cmd(&g, &p, 1000);
    assert(g.drive_active);
    /* Gear 1 = 50% of 0.80 m/s = 0.40 m/s */
    assert(fabsf(g.cmd_vx_mps - 0.40f) < 0.02f);

    /* Releasing LB deadman immediately stops drive */
    xinput[3] = 0x00;
    assert(owt_gamepad_decode_xinput(&g, xinput, sizeof(xinput), 1010));
    owt_gamepad_compute_cmd(&g, &p, 1010);
    assert(!g.drive_active && fabsf(g.cmd_vx_mps) < 1e-6f);

    /* 2. Xbox One / Series X|S GIP 0x20 packet: D-pad Right + LB + RX left */
    uint8_t gip[18] = {0};
    gip[0] = 0x20;
    gip[5] = 0x18; /* LB (0x10) + DPAD_RIGHT (0x08) */
    gip[14] = 0x01; gip[15] = 0x80; /* RX = -32767 -> +wz CCW */
    assert(owt_gamepad_decode_gip(&g, gip, sizeof(gip), 1020));
    owt_gamepad_compute_cmd(&g, &p, 1020);
    assert(g.proto == OWT_PAD_XBOX_ONE_GIP && g.oled_page_delta == +1);
    assert(g.drive_active && g.cmd_wz_radps > 0.5f);

    /* 3. Timeout after >500ms forces stop */
    owt_gamepad_compute_cmd(&g, &p, 1600);
    assert(!g.drive_active && fabsf(g.cmd_wz_radps) < 1e-6f);

    /* 4. CLI engine tokenizer, help & execution */
    static const owt_cli_cmd_t cmds[] = { {"ping", "test ping", cmd_ping} };
    owt_cli_t cli;
    owt_cli_init(&cli, cmds, 1, test_write, NULL, NULL);
    const char *seq = "ping hello\r\nhelp\r\n";
    for (size_t i = 0; seq[i]; i++) owt_cli_feed_char(&cli, seq[i]);
    assert(strstr(g_cli_out, "PONG argc=2 arg1=hello") != NULL);
    assert(strstr(g_cli_out, "OpenWheelTechC63A CLI Commands:") != NULL);

    printf("test_gamepad_cli PASS\n");
    return 0;
}
