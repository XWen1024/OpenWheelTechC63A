#include "board_c63a_hw11.h"
#include "bsp_gpio_io.h"
#include "bsp_uart_dma.h"
#include "bsp_can.h"

extern HCD_HandleTypeDef g_hhcd_fs;
extern void HardFault_Handler(void);

void NMI_Handler(void) {
    /* Clock security or NMI fallback */
}

void MemManage_Handler(void)  { HardFault_Handler(); }
void BusFault_Handler(void)   { HardFault_Handler(); }
void UsageFault_Handler(void) { HardFault_Handler(); }

void SysTick_Handler(void) {
    HAL_IncTick();
}

void EXTI0_IRQHandler(void) {
    bsp_estop_exti0_isr();
}

void CAN1_RX0_IRQHandler(void) {
    bsp_can1_rx0_irq_handler();
}

void CAN2_RX1_IRQHandler(void) {
    bsp_can2_rx1_irq_handler();
}

void CAN2_SCE_IRQHandler(void) {
    bsp_can2_sce_irq_handler();
}

void UART4_IRQHandler(void) {
    bsp_uart4_irq_handler();
}

void USART1_IRQHandler(void) {
    bsp_usart1_irq_handler();
}

void DMA1_Stream2_IRQHandler(void) {
    bsp_dma1_s2_irq_handler();
}

void DMA1_Stream4_IRQHandler(void) {
    bsp_dma1_s4_irq_handler();
}

void DMA2_Stream5_IRQHandler(void) {
    bsp_dma2_s5_irq_handler();
}

void DMA2_Stream7_IRQHandler(void) {
    bsp_dma2_s7_irq_handler();
}

void OTG_FS_IRQHandler(void) {
    HAL_HCD_IRQHandler(&g_hhcd_fs);
}
