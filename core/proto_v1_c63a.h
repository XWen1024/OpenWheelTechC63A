#ifndef OWT_PROTO_V1_C63A_H
#define OWT_PROTO_V1_C63A_H

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>

#define OWT_V1_HEAD      0x7BU
#define OWT_V1_TAIL      0x7DU
#define OWT_V1_RX_LEN    11U
#define OWT_V1_TX_LEN    24U

typedef struct {
    uint8_t  flag_stop;     /* 1 = enabled/clear, 0 = E-stop/fault/wait */
    int16_t  vx_mm_s;
    int16_t  vy_mm_s;
    int16_t  wz_mrad_s;
    int16_t  accel_x_raw;   /* Body frame (+ay_icm), ±2g */
    int16_t  accel_y_raw;   /* Body frame (-ax_icm), ±2g */
    int16_t  accel_z_raw;   /* Body frame (+az_icm), ±2g */
    int16_t  gyro_x_raw;    /* Body frame (+gy_icm), ±500 dps */
    int16_t  gyro_y_raw;    /* Body frame (-gx_icm), ±500 dps */
    int16_t  gyro_z_raw;    /* Body frame (+gz_icm), ±500 dps */
    uint16_t voltage_mv;
} owt_v1_feedback_t;

typedef enum {
    OWT_V1_CMD_NONE = 0,
    OWT_V1_CMD_VEL  = 1,    /* byte[1] == 0x00 */
    OWT_V1_CMD_RGB  = 2,    /* byte[1] == 0x04 (does NOT touch velocity!) */
    OWT_V1_CMD_IP   = 3     /* byte[1] == 0xFF (host IP for OLED display) */
} owt_v1_cmd_type_t;

typedef struct {
    owt_v1_cmd_type_t type;
    int16_t vx_mm_s;
    int16_t vy_mm_s;
    int16_t wz_mrad_s;
    uint8_t rgb_enable;
    uint8_t rgb_r, rgb_g, rgb_b;
    uint8_t ip[4];
} owt_v1_cmd_t;

typedef struct {
    uint8_t  buf[OWT_V1_RX_LEN];
    uint8_t  pos;
    uint32_t valid_frames;
    uint32_t bad_bcc;
    uint32_t bad_tail;
    uint32_t dropped_bytes;
} owt_v1_parser_t;

void owt_v1_parser_init(owt_v1_parser_t *p);
void owt_v1_encode_feedback(const owt_v1_feedback_t *fb, uint8_t out24[OWT_V1_TX_LEN]);
void owt_v1_encode_vel_cmd(int16_t vx_mm_s, int16_t vy_mm_s, int16_t wz_mrad_s,
                           uint8_t out11[OWT_V1_RX_LEN]);

/* Feed one byte; returns true and fills *out when a valid 11B frame completes */
bool owt_v1_parser_feed(owt_v1_parser_t *p, uint8_t byte, owt_v1_cmd_t *out);

#endif /* OWT_PROTO_V1_C63A_H */
