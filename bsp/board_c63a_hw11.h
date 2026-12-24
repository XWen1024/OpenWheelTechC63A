#ifndef OWT_BOARD_C63A_HW11_H
#define OWT_BOARD_C63A_HW11_H

#include "stm32f4xx_hal.h"

/* Place all DMA buffers explicitly in SRAM1/SRAM2 (NEVER CCMRAM!) */
#define OWT_DMA_BUF   __attribute__((section(".dma_buf"), aligned(4)))
#define OWT_NOINIT    __attribute__((section(".noinit"), aligned(4)))

/* Hardware Version Bits: {PD7, PD6, PC12} == 0b000 for C63A HW_1_1 */
#define OWT_VER0_PORT   GPIOC
#define OWT_VER0_PIN    GPIO_PIN_12
#define OWT_VER1_PORT   GPIOD
#define OWT_VER1_PIN    GPIO_PIN_6
#define OWT_VER2_PORT   GPIOD
#define OWT_VER2_PIN    GPIO_PIN_7

/* Hardware E-Stop (EXTI0 dedicated) */
#define OWT_ESTOP_PORT  GPIOE
#define OWT_ESTOP_PIN   GPIO_PIN_0

/* User Key, Buzzer (PD4, requires BP-PD4 jumper), Onboard Blue LED (PD5) */
#define OWT_KEY_PORT    GPIOD
#define OWT_KEY_PIN     GPIO_PIN_3
#define OWT_BUZZ_PORT   GPIOD
#define OWT_BUZZ_PIN    GPIO_PIN_4
#define OWT_LED_PORT    GPIOD
#define OWT_LED_PIN     GPIO_PIN_5

/* OLED SSD1306 4-wire Software SPI (PC13/14/15 MUST stay GPIO_SPEED_FREQ_LOW!) */
#define OWT_OLED_DC_PORT   GPIOE
#define OWT_OLED_DC_PIN    GPIO_PIN_4
#define OWT_OLED_RES_PORT  GPIOC
#define OWT_OLED_RES_PIN   GPIO_PIN_13
#define OWT_OLED_SDA_PORT  GPIOC
#define OWT_OLED_SDA_PIN   GPIO_PIN_14
#define OWT_OLED_SCL_PORT  GPIOC
#define OWT_OLED_SCL_PIN   GPIO_PIN_15

/* IMU ICM20948 Hardware I2C1 (PB6=SCL, PB7=SDA) */
#define OWT_IMU_I2C_PORT   GPIOB
#define OWT_IMU_SCL_PIN    GPIO_PIN_6
#define OWT_IMU_SDA_PIN    GPIO_PIN_7

/* 24V RGB Strip PWM (100 Hz): PE5=B(TIM9_CH1), PE6=R(TIM9_CH2), PB9=G(TIM11_CH1) */
#define OWT_RGB_B_PORT     GPIOE
#define OWT_RGB_B_PIN      GPIO_PIN_5
#define OWT_RGB_R_PORT     GPIOE
#define OWT_RGB_R_PIN      GPIO_PIN_6
#define OWT_RGB_G_PORT     GPIOB
#define OWT_RGB_G_PIN      GPIO_PIN_9

/* Extension Safety Digital Inputs (reclaimed from legacy TIM4 RC channels) */
#define OWT_EXT_IO_PORT    GPIOD
#define OWT_EXT_IO_PINS    (GPIO_PIN_12 | GPIO_PIN_13 | GPIO_PIN_14 | GPIO_PIN_15)

/* Flash A/B Parameter Banks (Sector 6 & Sector 7, 128 KB each) */
#define OWT_FLASH_BANK_A_ADDR   0x08040000UL
#define OWT_FLASH_BANK_B_ADDR   0x08060000UL
#define OWT_FLASH_BANK_SIZE     (128UL * 1024UL)
#define OWT_FLASH_BANK_A_SECTOR FLASH_SECTOR_6
#define OWT_FLASH_BANK_B_SECTOR FLASH_SECTOR_7

/* NVIC Priority Map (NVIC_PRIORITYGROUP_4, 0 = highest) */
#define OWT_PRIO_ESTOP      0U
#define OWT_PRIO_SYSTICK    1U
#define OWT_PRIO_CAN2       2U
#define OWT_PRIO_UART       3U
#define OWT_PRIO_DMA_AUX    4U
#define OWT_PRIO_USB        5U

void Error_Handler(void);

#endif /* OWT_BOARD_C63A_HW11_H */
