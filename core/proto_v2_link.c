#include "proto_v2_link.h"
#include "crc.h"
#include <string.h>

static void put_le16(uint8_t *d, uint16_t v) {
    d[0] = (uint8_t)(v & 0xFFU);
    d[1] = (uint8_t)((v >> 8) & 0xFFU);
}
static void put_le32(uint8_t *d, uint32_t v) {
    d[0] = (uint8_t)(v & 0xFFU);
    d[1] = (uint8_t)((v >> 8) & 0xFFU);
    d[2] = (uint8_t)((v >> 16) & 0xFFU);
    d[3] = (uint8_t)((v >> 24) & 0xFFU);
}
static uint16_t get_le16(const uint8_t *s) {
    return (uint16_t)((uint16_t)s[0] | ((uint16_t)s[1] << 8));
}
static uint32_t get_le32(const uint8_t *s) {
    return ((uint32_t)s[0]) | ((uint32_t)s[1] << 8) | ((uint32_t)s[2] << 16) | ((uint32_t)s[3] << 24);
}

void owt_v2_parser_init(owt_v2_parser_t *p) {
    memset(p, 0, sizeof(*p));
}

size_t owt_v2_encode(uint8_t msg_id, uint16_t seq, uint32_t ts_us,
                     const uint8_t *payload, uint8_t payload_len,
                     uint8_t *dst, size_t dst_cap) {
    if (!dst || payload_len > OWT_V2_MAX_PAYLOAD) return 0U;
    size_t total = (size_t)OWT_V2_PREAMBLE_LEN + (size_t)payload_len + (size_t)OWT_V2_CRC_LEN;
    if (dst_cap < total) return 0U;

    dst[0] = OWT_V2_SOF0;
    dst[1] = OWT_V2_SOF1;
    dst[2] = OWT_V2_VERSION;
    dst[3] = msg_id;
    put_le16(&dst[4], seq);
    put_le32(&dst[6], ts_us);
    dst[10] = payload_len;
    if (payload_len > 0U && payload != NULL) {
        memcpy(&dst[11], payload, payload_len);
    }
    uint16_t crc = owt_crc16_ccitt(dst, (size_t)OWT_V2_PREAMBLE_LEN + (size_t)payload_len);
    put_le16(&dst[OWT_V2_PREAMBLE_LEN + payload_len], crc);
    return total;
}

bool owt_v2_parser_feed(owt_v2_parser_t *p, uint8_t byte, owt_v2_frame_t *out) {
    if (!p || !out) return false;

    switch (p->state) {
        case 0:
            if (byte == OWT_V2_SOF0) {
                p->raw[0] = byte;
                p->pos = 1U;
                p->state = 1U;
            } else {
                p->dropped_bytes++;
            }
            return false;

        case 1:
            if (byte == OWT_V2_SOF1) {
                p->raw[1] = byte;
                p->pos = 2U;
                p->state = 2U;
            } else if (byte == OWT_V2_SOF0) {
                p->dropped_bytes++;
                p->raw[0] = byte;
                p->pos = 1U;
            } else {
                p->dropped_bytes += 2U;
                p->pos = 0U;
                p->state = 0U;
            }
            return false;

        case 2: /* Collecting preamble bytes 2..10 */
            p->raw[p->pos++] = byte;
            if (p->pos == OWT_V2_PREAMBLE_LEN) {
                if (p->raw[2] != OWT_V2_VERSION || p->raw[10] > OWT_V2_MAX_PAYLOAD) {
                    p->dropped_bytes += p->pos;
                    p->pos = 0U;
                    p->state = 0U;
                    return false;
                }
                p->expected_len = (uint8_t)(OWT_V2_PREAMBLE_LEN + p->raw[10] + OWT_V2_CRC_LEN);
                p->state = 3U;
            }
            return false;

        case 3: /* Payload + CRC16 */
            p->raw[p->pos++] = byte;
            if (p->pos >= p->expected_len) {
                uint8_t plen = p->raw[10];
                uint16_t rx_crc = get_le16(&p->raw[OWT_V2_PREAMBLE_LEN + plen]);
                uint16_t calc_crc = owt_crc16_ccitt(p->raw, (size_t)OWT_V2_PREAMBLE_LEN + (size_t)plen);
                p->pos = 0U;
                p->state = 0U;
                if (rx_crc != calc_crc) {
                    p->bad_crc++;
                    return false;
                }
                out->msg_id = p->raw[3];
                out->seq    = get_le16(&p->raw[4]);
                out->ts_us  = get_le32(&p->raw[6]);
                out->len    = plen;
                if (plen > 0U) {
                    memcpy(out->payload, &p->raw[11], plen);
                }
                p->valid_frames++;
                return true;
            }
            return false;

        default:
            p->pos = 0U;
            p->state = 0U;
            return false;
    }
}
