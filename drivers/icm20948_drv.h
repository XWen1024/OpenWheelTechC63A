#ifndef OWT_ICM20948_DRV_H
#define OWT_ICM20948_DRV_H

#include <stdint.h>
#include <stdbool.h>
#include "param_store.h"

typedef struct {
    bool     online;
    bool     mag_online;
    bool     calibrating;
    uint16_t cal_progress;   /* 0..200 */
    uint8_t  who_am_i;

    /* Raw sensor counts AFTER gyro bias removal, rotated into C63A V1 Body Frame:
     * +X forward, +Y left, +Z up (matching LINKv2 frame_codec.hpp!) */
    int16_t  ax_raw, ay_raw, az_raw;
    int16_t  gx_raw, gy_raw, gz_raw;

    /* Physical SI units in Body Frame */
    float    ax_mps2, ay_mps2, az_mps2;
    float    gx_rads, gy_rads, gz_rads;
    float    temp_c;

    /* Raw chip-frame latest gyro (for diagnostics & calibration) */
    int16_t  chip_gx_raw, chip_gy_raw, chip_gz_raw;

    uint32_t sample_count;
    uint32_t read_errors;
} owt_imu_data_t;

bool icm20948_init(void);
void icm20948_poll_200hz(owt_params_t *params, bool motors_moving);
bool icm20948_start_gyro_cal(void);
const owt_imu_data_t *icm20948_get(void);

#endif /* OWT_ICM20948_DRV_H */
