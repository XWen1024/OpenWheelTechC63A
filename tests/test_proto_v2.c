#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "proto_v2_link.h"

int main(void) {
    uint8_t payload[24];
    for (uint8_t i = 0; i < sizeof(payload); i++) payload[i] = (uint8_t)(i * 7U + 3U);

    uint8_t wire[OWT_V2_MAX_FRAME];
    size_t n = owt_v2_encode(OWT_V2_MSG_DRIVE_HEALTH, 0x1234U, 0xAABBCCDDUL,
                             payload, sizeof(payload), wire, sizeof(wire));
    assert(n == OWT_V2_PREAMBLE_LEN + sizeof(payload) + OWT_V2_CRC_LEN);

    owt_v2_parser_t p;
    owt_v2_parser_init(&p);
    owt_v2_frame_t out;

    /* Feed leading noise including stray 0xA5 */
    const uint8_t noise[] = {0x00, 0xA5, 0xA5, 0x11, 0x7B};
    for (size_t i = 0; i < sizeof(noise); i++) {
        assert(!owt_v2_parser_feed(&p, noise[i], &out));
    }

    int got = 0;
    for (size_t i = 0; i < n; i++) {
        if (owt_v2_parser_feed(&p, wire[i], &out)) {
            assert(out.msg_id == OWT_V2_MSG_DRIVE_HEALTH);
            assert(out.seq == 0x1234U);
            assert(out.ts_us == 0xAABBCCDDUL);
            assert(out.len == sizeof(payload));
            assert(memcmp(out.payload, payload, sizeof(payload)) == 0);
            got++;
        }
    }
    assert(got == 1 && p.valid_frames == 1 && p.bad_crc == 0);

    /* Corrupt 1 bit and ensure CRC16 catches it */
    wire[15] ^= 0x04U;
    got = 0;
    for (size_t i = 0; i < n; i++) {
        if (owt_v2_parser_feed(&p, wire[i], &out)) got++;
    }
    assert(got == 0 && p.bad_crc == 1);

    printf("test_proto_v2 PASS\n");
    return 0;
}
