#ifndef OWT_BSP_OLED_SPI_H
#define OWT_BSP_OLED_SPI_H

#include <stdint.h>
#include <stddef.h>

void bsp_oled_spi_init(void);
void bsp_oled_reset_pulse(void);
void bsp_oled_write_cmd(uint8_t cmd);
void bsp_oled_write_data_burst(const uint8_t *data, size_t len);

#endif /* OWT_BSP_OLED_SPI_H */
