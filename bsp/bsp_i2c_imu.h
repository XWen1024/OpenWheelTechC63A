#ifndef OWT_BSP_I2C_IMU_H
#define OWT_BSP_I2C_IMU_H

#include <stdint.h>
#include <stddef.h>
#include <stdbool.h>

void bsp_i2c_imu_init(void);
void bsp_i2c_imu_recover(void);

bool bsp_i2c_imu_write_reg(uint8_t dev7, uint8_t reg, uint8_t val);
bool bsp_i2c_imu_read_regs(uint8_t dev7, uint8_t reg, uint8_t *dst, size_t len);

uint32_t bsp_i2c_imu_error_count(void);
uint32_t bsp_i2c_imu_recover_count(void);

#endif /* OWT_BSP_I2C_IMU_H */
