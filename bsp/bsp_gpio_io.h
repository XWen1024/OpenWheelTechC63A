#ifndef OWT_BSP_GPIO_IO_H
#define OWT_BSP_GPIO_IO_H

#include <stdint.h>
#include <stdbool.h>

typedef enum {
    OWT_KEY_EVENT_NONE = 0,
    OWT_KEY_EVENT_SINGLE,
    OWT_KEY_EVENT_DOUBLE,
    OWT_KEY_EVENT_LONG
} owt_key_event_t;

void    bsp_gpio_init(uint8_t estop_active_level);
void    bsp_gpio_set_estop_active_level(uint8_t level);

uint8_t bsp_read_hw_version_bits(void); /* 0b000 == HW_1_1 */
uint8_t bsp_read_estop_raw_pin(void);   /* Raw PE0 logic level 0 or 1 */
bool    bsp_estop_debounced_active(uint32_t now_ms);
bool    bsp_estop_irq_triggered_consume(void);
void    bsp_estop_exti0_isr(void);

uint8_t bsp_read_ext_safety_io_mask(void); /* PD12..PD15 raw active-low bits */

owt_key_event_t bsp_key_poll(uint32_t now_ms);

void bsp_led_set(bool on);
void bsp_led_toggle(void);
void bsp_buzzer_set(bool on);

/* Solid-state 24V RGB strip PWM (0..255 per channel, NO pulsing/breathing!) */
void bsp_rgb_set(uint8_t r, uint8_t g, uint8_t b);

#endif /* OWT_BSP_GPIO_IO_H */
