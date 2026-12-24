#ifndef OWT_BSP_ADC_H
#define OWT_BSP_ADC_H

#include <stdint.h>

void     bsp_adc_init(void);
uint16_t bsp_adc_get_vbat_raw(void);
uint16_t bsp_adc_get_pot_raw(void);
uint16_t bsp_adc_get_battery_mv(float volt_scale);

#endif /* OWT_BSP_ADC_H */
