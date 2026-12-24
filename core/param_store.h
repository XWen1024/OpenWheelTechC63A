#ifndef OWT_PARAM_STORE_H
#define OWT_PARAM_STORE_H

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>
#include "owt_config.h"

typedef struct {
    /* Kinematics & Wheel Calibration */
    float    wheel_diameter_m;
    float    wheel_track_m;
    int8_t   left_dir;             /* +1 or -1 */
    int8_t   right_dir;            /* +1 or -1 */
    uint8_t  swap_lr;              /* 0 or 1 */
    uint8_t  _pad0;
    float    left_trim;            /* 0.80 .. 1.20 */
    float    right_trim;           /* 0.80 .. 1.20 */
    uint32_t encoder_cpr;          /* 4096 for 1024-line x4 */

    /* Motion & Safety Limits */
    float    max_vx_mps;
    float    max_wz_radps;
    float    accel_vx_mps2;
    float    decel_vx_mps2;
    float    accel_wz_radps2;
    uint16_t host_timeout_ms;      /* 100 .. 2000 */
    uint16_t max_rpm;              /* ZLAC protection ceiling (560 for 6.5") */
    uint16_t rated_cur_da;         /* 0.1A units (100 = 10.0A) */
    uint16_t max_cur_da;           /* 0.1A units (300 = 30.0A) */
    uint8_t  estop_active_level;   /* 1: PE0=1 is E-STOP (NC to GND); 0: PE0=0 is E-STOP */
    uint8_t  parking_mode_enable;  /* 0: disabled (default), 1: auto-park after 10s */
    uint8_t  tilt_guard_enable;    /* 1: tilt > tilt_limit_deg latches fault */
    uint8_t  slip_fault_latch;     /* 0: warn-only on ground (default), 1: latch fault */
    float    tilt_limit_deg;       /* default 35.0 deg */
    float    impact_g_limit;       /* default 3.5 g */

    /* Battery & Power */
    uint8_t  battery_chem;         /* owt_battery_chem_t (default 8S LiFePO4) */
    uint8_t  _pad1;
    uint16_t batt_warn_mv;
    uint16_t batt_cutoff_mv;
    uint16_t batt_capacity_mah;
    uint16_t batt_ir_mohm;
    uint16_t _pad2;
    float    adc_volt_scale;       /* calibration multiplier (default 1.000f) */

    /* IMU Zero Bias (persisted in Flash) */
    int16_t  gyro_bias_x;
    int16_t  gyro_bias_y;
    int16_t  gyro_bias_z;
    uint8_t  imu_gyro_bias_valid;
    uint8_t  imu_zero_gz_when_disarmed; /* 0: true gyro (default), 1: legacy clamp */

    /* Telemetry, OLED, Gamepad, Indicators */
    uint8_t  proto_mode;           /* owt_proto_mode_t (default V1_PURE) */
    uint8_t  telemetry_hz;         /* 20, 50, or 100 */
    uint8_t  oled_hero_mode;       /* owt_oled_hero_mode_t */
    uint8_t  rgb_brightness;       /* 0..255 */
    uint8_t  buzzer_mute;          /* 0 or 1 */
    uint8_t  gamepad_deadman_req;  /* 1: hold LB/RB to drive (default), 0: direct stick */
    float    gamepad_max_vx_mps;   /* default 0.80 m/s */
    float    gamepad_max_wz_radps; /* default 1.50 rad/s */
    float    gamepad_deadzone;     /* default 0.10 (10%) */
    uint8_t  can2_use_rpdo;        /* 1: probe RPDO0 & fallback to SDO */
    uint8_t  can2_timing_std;      /* 1: 85.7% sample point (default), 0: legacy 57.1% */
    uint16_t _reserved;
} owt_params_t;

/* On-Flash append-only record (16-byte aligned for clean STM32 word writes) */
typedef struct {
    uint32_t magic;
    uint16_t schema_ver;
    uint16_t payload_size;
    uint32_t seq;
    owt_params_t params;
    uint32_t crc32;
} owt_param_record_t;

typedef struct {
    bool (*read)(uint32_t addr, uint8_t *dst, size_t len, void *ctx);
    bool (*write)(uint32_t addr, const uint8_t *src, size_t len, void *ctx);
    bool (*erase_sector)(uint8_t bank_idx, void *ctx);
    void *ctx;
    uint32_t bank_addr[2];
    uint32_t bank_size;
} owt_flash_io_t;

typedef struct {
    owt_params_t current;
    uint32_t active_seq;
    uint8_t  active_bank;
    uint32_t next_write_offset;
    bool     loaded_from_flash;
    uint32_t record_count_in_bank;
} owt_param_store_t;

void owt_params_set_defaults(owt_params_t *p);
bool owt_params_validate(const owt_params_t *p);
void owt_params_clamp_or_default(owt_params_t *p);

void owt_param_store_init(owt_param_store_t *st, const owt_flash_io_t *io);
bool owt_param_store_save(owt_param_store_t *st, const owt_flash_io_t *io);
bool owt_param_store_reset_defaults(owt_param_store_t *st, const owt_flash_io_t *io);

/* Generic key/value access for CLI & AI Agent adapters */
bool owt_param_set_by_name(owt_params_t *p, const char *name, const char *val_str);
int  owt_param_format_by_name(const owt_params_t *p, const char *name, char *out, size_t out_sz);
size_t owt_param_count(void);
const char *owt_param_name_at(size_t idx);

#endif /* OWT_PARAM_STORE_H */
