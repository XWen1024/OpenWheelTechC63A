#ifndef OWT_BSP_CLOCK_TIME_H
#define OWT_BSP_CLOCK_TIME_H

#include <stdint.h>

void     bsp_clock_init(void);
uint32_t bsp_millis(void);
uint32_t bsp_micros(void);
uint32_t bsp_cycles(void);
void     bsp_delay_us(uint32_t us);
void     bsp_delay_ms(uint32_t ms);

#endif /* OWT_BSP_CLOCK_TIME_H */
