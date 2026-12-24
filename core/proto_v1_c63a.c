#include "proto_v1_c63a.h"
#include "crc.h"
#include <string.h>

static void put_be16(uint8_t *dst, uint16_t v) {
    dst[0] = (uint8_t)((v >> 8) & 0xFFU);
    dst[1] = (uint8_t)(v & 0xFFU);
}

static int16_t get_be_i16(const uint8_t *src) {
    return (int16_t)(((uint16_t)src[0] << 8) | (uint16_t)src[1]);
}

void owt_v1_parser_init(owt_v1_parser_t *p) {
    memset(p, 0, sizeof(*p));
}

void owt_v1_encode_feedback(const owt_v1_feedback_t *fb, uint8_t out24[OWT_V1_TX_LEN]) {
    out24[0] = OWT_V1_HEAD;
    out24[1] = fb->flag_stop ? 1U : 0U;
    put_be16(&out24[2],  (uint16_t)fb->vx_mm_s);
    put_be16(&out24[4],  (uint16_t)fb->vy_mm_s);
    put_be16(&out24[6],  (uint16_t)fb->wz_mrad_s);
    put_be16(&out24[8],  (uint16_t)fb->accel_x_raw);
    put_be16(&out24[10], (uint16_t)fb->accel_y_raw);
    put_be16(&out24[12], (uint16_t)fb->accel_z_raw);
    put_be16(&out24[14], (uint16_t)fb->gyro_x_raw);
    put_be16(&out24[16], (uint16_t)fb->gyro_y_raw);
    put_be16(&out24[18], (uint16_t)fb->gyro_z_raw);
    put_be16(&out24[20], fb->voltage_mv);
    out24[22] = owt_bcc_xor(out24, 22U);
    out24[23] = OWT_V1_TAIL;
}

void owt_v1_encode_vel_cmd(int16_t vx_mm_s, int16_t vy_mm_s, int16_t wz_mrad_s,
                           uint8_t out11[OWT_V1_RX_LEN]) {
    out11[0] = OWT_V1_HEAD;
    out11[1] = 0x00U;
    out11[2] = 0x00U;
    put_be16(&out11[3], (uint16_t)vx_mm_s);
    put_be16(&out11[5], (uint16_t)vy_mm_s);
    put_be16(&out11[7], (uint16_t)wz_mrad_s);
    out11[9]  = owt_bcc_xor(out11, 9U);
    out11[10] = OWT_V1_TAIL;
}

static void resync_after_error(owt_v1_parser_t *p) {
    /* Search for next 0x7B inside buf[1..pos-1] so back-to-back frames are never missed */
    for (uint8_t i = 1U; i < p->pos; i++) {
        if (p->buf[i] == OWT_V1_HEAD) {
            uint8_t rem = (uint8_t)(p->pos - i);
            memmove(p->buf, &p->buf[i], rem);
            p->dropped_bytes += i;
            p->pos = rem;
            return;
        }
    }
    p->dropped_bytes += p->pos;
    p->pos = 0U;
}

bool owt_v1_parser_feed(owt_v1_parser_t *p, uint8_t byte, owt_v1_cmd_t *out) {
    if (!p || !out) return false;

    if (p->pos == 0U) {
        if (byte != OWT_V1_HEAD) {
            p->dropped_bytes++;
            return false;
        }
        p->buf[0] = byte;
        p->pos = 1U;
        return false;
    }

    p->buf[p->pos++] = byte;
    if (p->pos < OWT_V1_RX_LEN) {
        return false;
    }

    /* Full 11 bytes collected */
    if (p->buf[10] != OWT_V1_TAIL) {
        p->bad_tail++;
        resync_after_error(p);
        return false;
    }
    uint8_t bcc = owt_bcc_xor(p->buf, 9U);
    if (bcc != p->buf[9]) {
        p->bad_bcc++;
        resync_after_error(p);
        return false;
    }

    memset(out, 0, sizeof(*out));
    uint8_t mode = p->buf[1];
    if (mode == 0x00U || mode == 0x01U || mode == 0x02U) {
        out->type      = OWT_V1_CMD_VEL;
        out->vx_mm_s   = get_be_i16(&p->buf[3]);
        out->vy_mm_s   = get_be_i16(&p->buf[5]);
        out->wz_mrad_s = get_be_i16(&p->buf[7]);
    } else if (mode == 0x04U) {
        out->type       = OWT_V1_CMD_RGB;
        out->rgb_enable = p->buf[2] ? 1U : 0U;
        out->rgb_r      = p->buf[3];
        out->rgb_g      = p->buf[4];
        out->rgb_b      = p->buf[5];
    } else if (mode == 0xFFU) {
        out->type  = OWT_V1_CMD_IP;
        out->ip[0] = p->buf[3];
        out->ip[1] = p->buf[4];
        out->ip[2] = p->buf[5];
        out->ip[3] = p->buf[6];
    } else {
        out->type = OWT_V1_CMD_NONE;
    }

    p->pos = 0U;
    p->valid_frames++;
    return (out->type != OWT_V1_CMD_NONE);
}
