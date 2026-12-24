#include "bsp_oled_spi.h"
#include "board_c63a_hw11.h"
#include "bsp_clock_time.h"

/* Backup-domain GPIO PC13/14/15 MUST remain GPIO_SPEED_FREQ_LOW (<=2 MHz, <=3 mA) */
static inline void oled_dc_set(void)  { OWT_OLED_DC_PORT->BSRR  = OWT_OLED_DC_PIN; }
static inline void oled_dc_clr(void)  { OWT_OLED_DC_PORT->BSRR  = (uint32_t)OWT_OLED_DC_PIN << 16U; }
static inline void oled_res_set(void) { OWT_OLED_RES_PORT->BSRR = OWT_OLED_RES_PIN; }
static inline void oled_res_clr(void) { OWT_OLED_RES_PORT->BSRR = (uint32_t)OWT_OLED_RES_PIN << 16U; }
static inline void oled_sda_set(void) { OWT_OLED_SDA_PORT->BSRR = OWT_OLED_SDA_PIN; }
static inline void oled_sda_clr(void) { OWT_OLED_SDA_PORT->BSRR = (uint32_t)OWT_OLED_SDA_PIN << 16U; }
static inline void oled_scl_set(void) { OWT_OLED_SCL_PORT->BSRR = OWT_OLED_SCL_PIN; }
static inline void oled_scl_clr(void) { OWT_OLED_SCL_PORT->BSRR = (uint32_t)OWT_OLED_SCL_PIN << 16U; }

/* ~300 ns half-period pacing at 168 MHz keeps SCL <= 1.6 MHz (safe for PC13..15) */
static inline void oled_spi_pace(void) {
    __NOP(); __NOP(); __NOP(); __NOP(); __NOP(); __NOP(); __NOP(); __NOP();
    __NOP(); __NOP(); __NOP(); __NOP(); __NOP(); __NOP(); __NOP(); __NOP();
    __NOP(); __NOP(); __NOP(); __NOP(); __NOP(); __NOP(); __NOP(); __NOP();
}

static inline void oled_shift_byte(uint8_t b) {
    for (uint8_t i = 0U; i < 8U; i++) {
        oled_scl_clr();
        if ((b & 0x80U) != 0U) {
            oled_sda_set();
        } else {
            oled_sda_clr();
        }
        oled_spi_pace();
        oled_scl_set();
        oled_spi_pace();
        b <<= 1U;
    }
}

void bsp_oled_spi_init(void) {
    __HAL_RCC_GPIOC_CLK_ENABLE();
    __HAL_RCC_GPIOE_CLK_ENABLE();

    GPIO_InitTypeDef g = {0};
    g.Mode  = GPIO_MODE_OUTPUT_PP;
    g.Pull  = GPIO_NOPULL;
    g.Speed = GPIO_SPEED_FREQ_LOW; /* Mandatory for PC13/14/15! */

    g.Pin = OWT_OLED_DC_PIN;
    HAL_GPIO_Init(OWT_OLED_DC_PORT, &g);

    g.Pin = OWT_OLED_RES_PIN | OWT_OLED_SDA_PIN | OWT_OLED_SCL_PIN;
    HAL_GPIO_Init(GPIOC, &g);

    oled_res_set();
    oled_dc_set();
    oled_scl_set();
    oled_sda_clr();
}

void bsp_oled_reset_pulse(void) {
    oled_res_clr();
    bsp_delay_ms(20U);
    oled_res_set();
    bsp_delay_ms(20U);
}

void bsp_oled_write_cmd(uint8_t cmd) {
    oled_dc_clr();
    oled_shift_byte(cmd);
    oled_dc_set();
}

void bsp_oled_write_data_burst(const uint8_t *data, size_t len) {
    if (!data || len == 0U) return;
    oled_dc_set();
    for (size_t i = 0U; i < len; i++) {
        oled_shift_byte(data[i]);
    }
}
