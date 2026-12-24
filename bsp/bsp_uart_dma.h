#ifndef OWT_BSP_UART_DMA_H
#define OWT_BSP_UART_DMA_H

#include <stdint.h>
#include <stddef.h>
#include <stdbool.h>

void bsp_uarts_init(uint32_t uart4_baud, uint32_t usart1_baud);

/* UART4 (ROS2 dedicated, upper Type-C) */
uint32_t bsp_uart4_read(uint8_t *dst, uint32_t max_len);
bool     bsp_uart4_send_dma(const uint8_t *data, uint16_t len);
bool     bsp_uart4_tx_busy(void);
uint32_t bsp_uart4_error_count(void);

/* USART1 (CLI console, lower Type-C) — 4 KB non-blocking DMA ring */
uint32_t bsp_usart1_read(uint8_t *dst, uint32_t max_len);
uint32_t bsp_usart1_write(const uint8_t *data, uint32_t len);
void     bsp_usart1_kick_tx(void);
bool     bsp_usart1_set_baud(uint32_t baud);
uint32_t bsp_usart1_get_baud(void);
uint32_t bsp_usart1_dropped_tx(void);
uint32_t bsp_usart1_error_count(void);

/* IRQ hooks called from stm32f4xx_it.c */
void bsp_uart4_irq_handler(void);
void bsp_usart1_irq_handler(void);
void bsp_dma1_s2_irq_handler(void);
void bsp_dma1_s4_irq_handler(void);
void bsp_dma2_s5_irq_handler(void);
void bsp_dma2_s7_irq_handler(void);

#endif /* OWT_BSP_UART_DMA_H */
