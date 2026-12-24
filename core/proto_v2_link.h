#ifndef OWT_PROTO_V2_LINK_H
#define OWT_PROTO_V2_LINK_H

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>

#define OWT_V2_SOF0         0xA5U
#define OWT_V2_SOF1         0x5AU
#define OWT_V2_VERSION      2U
#define OWT_V2_HEADER_LEN   10U  /* SOF(2)+VER(1)+ID(1)+SEQ(2)+TS(4) ... wait: +LEN(1)=11 */
#define OWT_V2_PREAMBLE_LEN 11U  /* SOF0,SOF1,VER,MSG_ID,SEQ(2),TS_US(4),LEN(1) */
#define OWT_V2_CRC_LEN      2U
#define OWT_V2_MAX_PAYLOAD  96U
#define OWT_V2_MAX_FRAME    (OWT_V2_PREAMBLE_LEN + OWT_V2_MAX_PAYLOAD + OWT_V2_CRC_LEN)

/* Telemetry Message IDs (STM32 -> Host) */
#define OWT_V2_MSG_ODOM_IMU      0x10U
#define OWT_V2_MSG_DRIVE_HEALTH  0x11U
#define OWT_V2_MSG_SAFETY_DIAG   0x12U
#define OWT_V2_MSG_SYS_META      0x13U
#define OWT_V2_MSG_GAMEPAD_STATE 0x14U

/* Command Message IDs (Host -> STM32) */
#define OWT_V2_CMD_SUBSCRIBE     0x20U
#define OWT_V2_CMD_VEL           0x21U
#define OWT_V2_CMD_CLEAR_FAULT   0x22U
#define OWT_V2_CMD_SET_INDICATOR 0x23U

typedef struct {
    uint8_t  msg_id;
    uint16_t seq;
    uint32_t ts_us;
    uint8_t  len;
    uint8_t  payload[OWT_V2_MAX_PAYLOAD];
} owt_v2_frame_t;

typedef struct {
    uint8_t  state;
    uint8_t  raw[OWT_V2_MAX_FRAME];
    uint8_t  pos;
    uint8_t  expected_len;
    uint32_t valid_frames;
    uint32_t bad_crc;
    uint32_t dropped_bytes;
} owt_v2_parser_t;

void owt_v2_parser_init(owt_v2_parser_t *p);

/* Encode frame into dst (must be >= OWT_V2_MAX_FRAME); returns total byte length or 0 on error */
size_t owt_v2_encode(uint8_t msg_id, uint16_t seq, uint32_t ts_us,
                     const uint8_t *payload, uint8_t payload_len,
                     uint8_t *dst, size_t dst_cap);

/* Stream-parse one byte; returns true when valid CRC16 frame completes */
bool owt_v2_parser_feed(owt_v2_parser_t *p, uint8_t byte, owt_v2_frame_t *out);

#endif /* OWT_PROTO_V2_LINK_H */
