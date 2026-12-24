#include "icm20948_drv.h"
#include "bsp_i2c_imu.h"
#include "bsp_clock_time.h"
#include <string.h>

#define ICM_ADDR          0x68U
#define AK09916_ADDR      0x0CU

#define REG_BANK_SEL      0x7FU
#define BANK_0            0x00U
#define BANK_2            0x20U

/* Bank 0 */
#define REG_WHO_AM_I      0x00U
#define REG_USER_CTRL     0x03U
#define REG_PWR_MGMT_1    0x06U
#define REG_INT_PIN_CFG   0x0FU
#define REG_ACCEL_XOUT_H  0x2DU

/* Bank 2 */
#define REG_GYRO_SMPLRT   0x00U
#define REG_GYRO_CFG_1    0x01U
#define REG_ACCEL_SMPLRT2 0x11U
#define REG_ACCEL_CFG     0x14U

/* Exact LINKv2 scaling constants (frame_codec.hpp):
 * Accel +-2g  -> 16384 LSB/g -> 1671.84 LSB/(m/s^2) -> 0.00059814453f m/s^2 per LSB
 * Gyro +-500dps -> 65.536 LSB/dps -> 0.00026644f rad/s per LSB */
#define ICM_ACCEL_SCALE_MPS2 0.00059814453125f
#define ICM_GYRO_SCALE_RADS  0.0002664400f
#define ICM_CAL_SAMPLES      200U

static owt_imu_data_t g_imu;
static int32_t  g_cal_sum_x = 0, g_cal_sum_y = 0, g_cal_sum_z = 0;
static int16_t  g_cal_min_x = 0, g_cal_max_x = 0;
static int16_t  g_cal_min_y = 0, g_cal_max_y = 0;
static int16_t  g_cal_min_z = 0, g_cal_max_z = 0;

static int16_t clamp_i16(int32_t v) {
    if (v > 32767) return 32767;
    if (v < -32768) return -32768;
    return (int16_t)v;
}

bool icm20948_init(void) {
    memset(&g_imu, 0, sizeof(g_imu));
    bsp_i2c_imu_init();

    if (!bsp_i2c_imu_write_reg(ICM_ADDR, REG_BANK_SEL, BANK_0)) return false;

    uint8_t who = 0U;
    if (!bsp_i2c_imu_read_regs(ICM_ADDR, REG_WHO_AM_I, &who, 1U)) return false;
    g_imu.who_am_i = who;
    if (who != 0xEAU) return false;

    /* Soft reset + wake with Auto Clock */
    (void)bsp_i2c_imu_write_reg(ICM_ADDR, REG_PWR_MGMT_1, 0x80U);
    bsp_delay_ms(50U);

    if (!bsp_i2c_imu_write_reg(ICM_ADDR, REG_BANK_SEL, BANK_0)) return false;
    if (!bsp_i2c_imu_write_reg(ICM_ADDR, REG_USER_CTRL, 0x00U)) return false;
    if (!bsp_i2c_imu_write_reg(ICM_ADDR, REG_PWR_MGMT_1, 0x01U)) return false;
    bsp_delay_ms(10U);

    /* Bank 2: ODR ~225 Hz (div=4), Gyro +-500 dps + DLPF=6 (0x33),
     * Accel +-2g + DLPF=3 (50.4 Hz, 0x19) so sharp door-threshold bumps pass cleanly! */
    if (!bsp_i2c_imu_write_reg(ICM_ADDR, REG_BANK_SEL, BANK_2)) return false;
    if (!bsp_i2c_imu_write_reg(ICM_ADDR, REG_GYRO_SMPLRT, 0x04U)) return false;
    if (!bsp_i2c_imu_write_reg(ICM_ADDR, REG_GYRO_CFG_1,  0x33U)) return false;
    if (!bsp_i2c_imu_write_reg(ICM_ADDR, REG_ACCEL_SMPLRT2, 0x04U)) return false;
    if (!bsp_i2c_imu_write_reg(ICM_ADDR, REG_ACCEL_CFG,   0x19U)) return false;

    /* Return to Bank 0 for fast continuous burst reads */
    if (!bsp_i2c_imu_write_reg(ICM_ADDR, REG_BANK_SEL, BANK_0)) return false;

    /* Optional bypass check for AK09916 magnetometer (NEVER fail 6-axis IMU if absent!) */
    if (bsp_i2c_imu_write_reg(ICM_ADDR, REG_INT_PIN_CFG, 0x02U)) {
        uint8_t mag_id = 0U;
        if (bsp_i2c_imu_read_regs(AK09916_ADDR, 0x01U, &mag_id, 1U) && mag_id == 0x09U) {
            (void)bsp_i2c_imu_write_reg(AK09916_ADDR, 0x31U, 0x08U); /* 100 Hz continuous */
            g_imu.mag_online = true;
        }
    }

    g_imu.online = true;
    return true;
}

bool icm20948_start_gyro_cal(void) {
    if (!g_imu.online) return false;
    g_imu.calibrating  = true;
    g_imu.cal_progress = 0U;
    g_cal_sum_x = g_cal_sum_y = g_cal_sum_z = 0;
    return true;
}

void icm20948_poll_200hz(owt_params_t *params, bool motors_moving) {
    if (!g_imu.online) return;

    uint8_t buf[14];
    if (!bsp_i2c_imu_read_regs(ICM_ADDR, REG_ACCEL_XOUT_H, buf, sizeof(buf))) {
        g_imu.read_errors++;
        return;
    }

    int16_t raw_ax = (int16_t)(((uint16_t)buf[0] << 8U) | buf[1]);
    int16_t raw_ay = (int16_t)(((uint16_t)buf[2] << 8U) | buf[3]);
    int16_t raw_az = (int16_t)(((uint16_t)buf[4] << 8U) | buf[5]);
    int16_t raw_gx = (int16_t)(((uint16_t)buf[6] << 8U) | buf[7]);
    int16_t raw_gy = (int16_t)(((uint16_t)buf[8] << 8U) | buf[9]);
    int16_t raw_gz = (int16_t)(((uint16_t)buf[10] << 8U) | buf[11]);
    int16_t raw_tp = (int16_t)(((uint16_t)buf[12] << 8U) | buf[13]);

    g_imu.chip_gx_raw = raw_gx;
    g_imu.chip_gy_raw = raw_gy;
    g_imu.chip_gz_raw = raw_gz;

    /* Non-blocking stationary gyro zero-bias calibration (200 samples = 1.0 s) */
    if (g_imu.calibrating) {
        if (motors_moving) {
            /* Abort calibration if chassis is moving */
            g_imu.calibrating  = false;
            g_imu.cal_progress = 0U;
        } else {
            if (g_imu.cal_progress == 0U) {
                g_cal_min_x = g_cal_max_x = raw_gx;
                g_cal_min_y = g_cal_max_y = raw_gy;
                g_cal_min_z = g_cal_max_z = raw_gz;
            } else {
                if (raw_gx < g_cal_min_x) g_cal_min_x = raw_gx;
                if (raw_gx > g_cal_max_x) g_cal_max_x = raw_gx;
                if (raw_gy < g_cal_min_y) g_cal_min_y = raw_gy;
                if (raw_gy > g_cal_max_y) g_cal_max_y = raw_gy;
                if (raw_gz < g_cal_min_z) g_cal_min_z = raw_gz;
                if (raw_gz > g_cal_max_z) g_cal_max_z = raw_gz;
            }
            g_cal_sum_x += raw_gx;
            g_cal_sum_y += raw_gy;
            g_cal_sum_z += raw_gz;
            g_imu.cal_progress++;

            if (g_imu.cal_progress >= ICM_CAL_SAMPLES) {
                g_imu.calibrating = false;
                /* Reject if excessive vibration / motion (> ~6 dps peak-to-peak) */
                int32_t sx = g_cal_max_x - g_cal_min_x;
                int32_t sy = g_cal_max_y - g_cal_min_y;
                int32_t sz = g_cal_max_z - g_cal_min_z;
                if (params && sx < 400 && sy < 400 && sz < 400) {
                    params->gyro_bias_x = (int16_t)(g_cal_sum_x / (int32_t)ICM_CAL_SAMPLES);
                    params->gyro_bias_y = (int16_t)(g_cal_sum_y / (int32_t)ICM_CAL_SAMPLES);
                    params->gyro_bias_z = (int16_t)(g_cal_sum_z / (int32_t)ICM_CAL_SAMPLES);
                    params->imu_gyro_bias_valid = 1U;
                }
            }
        }
    }

    int32_t gx_corr = raw_gx;
    int32_t gy_corr = raw_gy;
    int32_t gz_corr = raw_gz;
    if (params && params->imu_gyro_bias_valid) {
        gx_corr -= params->gyro_bias_x;
        gy_corr -= params->gyro_bias_y;
        gz_corr -= params->gyro_bias_z;
    }

    /* PCB -> C63A Body Frame rotation (-90 deg about Z, verified against LINKv2):
     * ax_body = +ay_icm, ay_body = -ax_icm, az_body = +az_icm
     * gx_body = +gy_icm, gy_body = -gx_icm, gz_body = +gz_icm */
    g_imu.ax_raw = raw_ay;
    g_imu.ay_raw = clamp_i16(-(int32_t)raw_ax);
    g_imu.az_raw = raw_az;

    g_imu.gx_raw = clamp_i16(gy_corr);
    g_imu.gy_raw = clamp_i16(-gx_corr);
    g_imu.gz_raw = clamp_i16(gz_corr);

    g_imu.ax_mps2 = (float)g_imu.ax_raw * ICM_ACCEL_SCALE_MPS2;
    g_imu.ay_mps2 = (float)g_imu.ay_raw * ICM_ACCEL_SCALE_MPS2;
    g_imu.az_mps2 = (float)g_imu.az_raw * ICM_ACCEL_SCALE_MPS2;

    g_imu.gx_rads = (float)g_imu.gx_raw * ICM_GYRO_SCALE_RADS;
    g_imu.gy_rads = (float)g_imu.gy_raw * ICM_GYRO_SCALE_RADS;
    g_imu.gz_rads = (float)g_imu.gz_raw * ICM_GYRO_SCALE_RADS;

    g_imu.temp_c  = ((float)raw_tp - 21.0f) / 333.87f + 21.0f;
    g_imu.sample_count++;
}

const owt_imu_data_t *icm20948_get(void) {
    return &g_imu;
}
