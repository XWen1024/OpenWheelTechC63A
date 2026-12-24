/* OpenWheelTechC63A — GNU AS Startup for STM32F407VET6 (Cortex-M4F, 82 IRQs) */
  .syntax unified
  .cpu cortex-m4
  .fpu fpv4-sp-d16
  .thumb

.global g_pfnVectors
.global Default_Handler

.word _sidata
.word _sdata
.word _edata
.word _sbss
.word _ebss

  .section .text.Reset_Handler
  .weak Reset_Handler
  .type Reset_Handler, %function
Reset_Handler:
  ldr   sp, =_estack

  /* Copy .data initializers from Flash to SRAM */
  ldr   r0, =_sdata
  ldr   r1, =_edata
  ldr   r2, =_sidata
  movs  r3, #0
  b     LoopCopyDataInit

CopyDataInit:
  ldr   r4, [r2, r3]
  str   r4, [r0, r3]
  adds  r3, r3, #4

LoopCopyDataInit:
  adds  r4, r0, r3
  cmp   r4, r1
  bcc   CopyDataInit

  /* Zero-fill .bss (intentionally leaves .noinit untouched!) */
  ldr   r2, =_sbss
  ldr   r4, =_ebss
  movs  r3, #0
  b     LoopFillZerobss

FillZerobss:
  str   r3, [r2]
  adds  r2, r2, #4

LoopFillZerobss:
  cmp   r2, r4
  bcc   FillZerobss

  /* Early check for magic soft-reset jump to ROM System Bootloader BEFORE SystemInit/IWDG */
  bl    owt_early_bootloader_check

  /* Initialize FPU and basic system state */
  bl    SystemInit
  bl    __libc_init_array
  bl    main
  bx    lr
.size Reset_Handler, .-Reset_Handler

/* Fault handler trampoline capturing active MSP/PSP stack frame into C blackbox */
  .section .text.HardFault_Handler,"ax",%progbits
  .weak HardFault_Handler
  .type HardFault_Handler, %function
HardFault_Handler:
  tst   lr, #4
  ite   eq
  mrseq r0, msp
  mrsne r0, psp
  mov   r1, lr
  b     owt_hardfault_capture_c
.size HardFault_Handler, .-HardFault_Handler

  .section .text.Default_Handler,"ax",%progbits
Default_Handler:
Infinite_Loop:
  b     Infinite_Loop
.size Default_Handler, .-Default_Handler

/* Vector Table: Cortex-M4 Core (16) + STM32F407xx IRQs (0..81) */
  .section .isr_vector,"a",%progbits
  .type g_pfnVectors, %object
g_pfnVectors:
  .word _estack
  .word Reset_Handler
  .word NMI_Handler
  .word HardFault_Handler
  .word MemManage_Handler
  .word BusFault_Handler
  .word UsageFault_Handler
  .word 0
  .word 0
  .word 0
  .word 0
  .word SVC_Handler
  .word DebugMon_Handler
  .word 0
  .word PendSV_Handler
  .word SysTick_Handler

  /* External Interrupts 0..81 (exact match to stm32f407xx.h) */
  .word WWDG_IRQHandler                   /* 0 */
  .word PVD_IRQHandler                    /* 1 */
  .word TAMP_STAMP_IRQHandler             /* 2 */
  .word RTC_WKUP_IRQHandler               /* 3 */
  .word FLASH_IRQHandler                  /* 4 */
  .word RCC_IRQHandler                    /* 5 */
  .word EXTI0_IRQHandler                  /* 6 */
  .word EXTI1_IRQHandler                  /* 7 */
  .word EXTI2_IRQHandler                  /* 8 */
  .word EXTI3_IRQHandler                  /* 9 */
  .word EXTI4_IRQHandler                  /* 10 */
  .word DMA1_Stream0_IRQHandler           /* 11 */
  .word DMA1_Stream1_IRQHandler           /* 12 */
  .word DMA1_Stream2_IRQHandler           /* 13 */
  .word DMA1_Stream3_IRQHandler           /* 14 */
  .word DMA1_Stream4_IRQHandler           /* 15 */
  .word DMA1_Stream5_IRQHandler           /* 16 */
  .word DMA1_Stream6_IRQHandler           /* 17 */
  .word ADC_IRQHandler                    /* 18 */
  .word CAN1_TX_IRQHandler                /* 19 */
  .word CAN1_RX0_IRQHandler               /* 20 */
  .word CAN1_RX1_IRQHandler               /* 21 */
  .word CAN1_SCE_IRQHandler               /* 22 */
  .word EXTI9_5_IRQHandler                /* 23 */
  .word TIM1_BRK_TIM9_IRQHandler          /* 24 */
  .word TIM1_UP_TIM10_IRQHandler          /* 25 */
  .word TIM1_TRG_COM_TIM11_IRQHandler     /* 26 */
  .word TIM1_CC_IRQHandler                /* 27 */
  .word TIM2_IRQHandler                   /* 28 */
  .word TIM3_IRQHandler                   /* 29 */
  .word TIM4_IRQHandler                   /* 30 */
  .word I2C1_EV_IRQHandler                /* 31 */
  .word I2C1_ER_IRQHandler                /* 32 */
  .word I2C2_EV_IRQHandler                /* 33 */
  .word I2C2_ER_IRQHandler                /* 34 */
  .word SPI1_IRQHandler                   /* 35 */
  .word SPI2_IRQHandler                   /* 36 */
  .word USART1_IRQHandler                 /* 37 */
  .word USART2_IRQHandler                 /* 38 */
  .word USART3_IRQHandler                 /* 39 */
  .word EXTI15_10_IRQHandler              /* 40 */
  .word RTC_Alarm_IRQHandler              /* 41 */
  .word OTG_FS_WKUP_IRQHandler            /* 42 */
  .word TIM8_BRK_TIM12_IRQHandler         /* 43 */
  .word TIM8_UP_TIM13_IRQHandler          /* 44 */
  .word TIM8_TRG_COM_TIM14_IRQHandler     /* 45 */
  .word TIM8_CC_IRQHandler                /* 46 */
  .word DMA1_Stream7_IRQHandler           /* 47 */
  .word FSMC_IRQHandler                   /* 48 */
  .word SDIO_IRQHandler                   /* 49 */
  .word TIM5_IRQHandler                   /* 50 */
  .word SPI3_IRQHandler                   /* 51 */
  .word UART4_IRQHandler                  /* 52 */
  .word UART5_IRQHandler                  /* 53 */
  .word TIM6_DAC_IRQHandler               /* 54 */
  .word TIM7_IRQHandler                   /* 55 */
  .word DMA2_Stream0_IRQHandler           /* 56 */
  .word DMA2_Stream1_IRQHandler           /* 57 */
  .word DMA2_Stream2_IRQHandler           /* 58 */
  .word DMA2_Stream3_IRQHandler           /* 59 */
  .word DMA2_Stream4_IRQHandler           /* 60 */
  .word ETH_IRQHandler                    /* 61 */
  .word ETH_WKUP_IRQHandler               /* 62 */
  .word CAN2_TX_IRQHandler                /* 63 */
  .word CAN2_RX0_IRQHandler               /* 64 */
  .word CAN2_RX1_IRQHandler               /* 65 */
  .word CAN2_SCE_IRQHandler               /* 66 */
  .word OTG_FS_IRQHandler                 /* 67 */
  .word DMA2_Stream5_IRQHandler           /* 68 */
  .word DMA2_Stream6_IRQHandler           /* 69 */
  .word DMA2_Stream7_IRQHandler           /* 70 */
  .word USART6_IRQHandler                 /* 71 */
  .word I2C3_EV_IRQHandler                /* 72 */
  .word I2C3_ER_IRQHandler                /* 73 */
  .word OTG_HS_EP1_OUT_IRQHandler         /* 74 */
  .word OTG_HS_EP1_IN_IRQHandler          /* 75 */
  .word OTG_HS_WKUP_IRQHandler            /* 76 */
  .word OTG_HS_IRQHandler                 /* 77 */
  .word DCMI_IRQHandler                   /* 78 */
  .word 0                                 /* 79 Reserved */
  .word HASH_RNG_IRQHandler               /* 80 */
  .word FPU_IRQHandler                    /* 81 */
.size g_pfnVectors, .-g_pfnVectors

  .macro DEF_WEAK name
    .weak \name
    .thumb_set \name, Default_Handler
  .endm

  DEF_WEAK NMI_Handler
  DEF_WEAK MemManage_Handler
  DEF_WEAK BusFault_Handler
  DEF_WEAK UsageFault_Handler
  DEF_WEAK SVC_Handler
  DEF_WEAK DebugMon_Handler
  DEF_WEAK PendSV_Handler
  DEF_WEAK SysTick_Handler
  DEF_WEAK WWDG_IRQHandler
  DEF_WEAK PVD_IRQHandler
  DEF_WEAK TAMP_STAMP_IRQHandler
  DEF_WEAK RTC_WKUP_IRQHandler
  DEF_WEAK FLASH_IRQHandler
  DEF_WEAK RCC_IRQHandler
  DEF_WEAK EXTI0_IRQHandler
  DEF_WEAK EXTI1_IRQHandler
  DEF_WEAK EXTI2_IRQHandler
  DEF_WEAK EXTI3_IRQHandler
  DEF_WEAK EXTI4_IRQHandler
  DEF_WEAK DMA1_Stream0_IRQHandler
  DEF_WEAK DMA1_Stream1_IRQHandler
  DEF_WEAK DMA1_Stream2_IRQHandler
  DEF_WEAK DMA1_Stream3_IRQHandler
  DEF_WEAK DMA1_Stream4_IRQHandler
  DEF_WEAK DMA1_Stream5_IRQHandler
  DEF_WEAK DMA1_Stream6_IRQHandler
  DEF_WEAK ADC_IRQHandler
  DEF_WEAK CAN1_TX_IRQHandler
  DEF_WEAK CAN1_RX0_IRQHandler
  DEF_WEAK CAN1_RX1_IRQHandler
  DEF_WEAK CAN1_SCE_IRQHandler
  DEF_WEAK EXTI9_5_IRQHandler
  DEF_WEAK TIM1_BRK_TIM9_IRQHandler
  DEF_WEAK TIM1_UP_TIM10_IRQHandler
  DEF_WEAK TIM1_TRG_COM_TIM11_IRQHandler
  DEF_WEAK TIM1_CC_IRQHandler
  DEF_WEAK TIM2_IRQHandler
  DEF_WEAK TIM3_IRQHandler
  DEF_WEAK TIM4_IRQHandler
  DEF_WEAK I2C1_EV_IRQHandler
  DEF_WEAK I2C1_ER_IRQHandler
  DEF_WEAK I2C2_EV_IRQHandler
  DEF_WEAK I2C2_ER_IRQHandler
  DEF_WEAK SPI1_IRQHandler
  DEF_WEAK SPI2_IRQHandler
  DEF_WEAK USART1_IRQHandler
  DEF_WEAK USART2_IRQHandler
  DEF_WEAK USART3_IRQHandler
  DEF_WEAK EXTI15_10_IRQHandler
  DEF_WEAK RTC_Alarm_IRQHandler
  DEF_WEAK OTG_FS_WKUP_IRQHandler
  DEF_WEAK TIM8_BRK_TIM12_IRQHandler
  DEF_WEAK TIM8_UP_TIM13_IRQHandler
  DEF_WEAK TIM8_TRG_COM_TIM14_IRQHandler
  DEF_WEAK TIM8_CC_IRQHandler
  DEF_WEAK DMA1_Stream7_IRQHandler
  DEF_WEAK FSMC_IRQHandler
  DEF_WEAK SDIO_IRQHandler
  DEF_WEAK TIM5_IRQHandler
  DEF_WEAK SPI3_IRQHandler
  DEF_WEAK UART4_IRQHandler
  DEF_WEAK UART5_IRQHandler
  DEF_WEAK TIM6_DAC_IRQHandler
  DEF_WEAK TIM7_IRQHandler
  DEF_WEAK DMA2_Stream0_IRQHandler
  DEF_WEAK DMA2_Stream1_IRQHandler
  DEF_WEAK DMA2_Stream2_IRQHandler
  DEF_WEAK DMA2_Stream3_IRQHandler
  DEF_WEAK DMA2_Stream4_IRQHandler
  DEF_WEAK ETH_IRQHandler
  DEF_WEAK ETH_WKUP_IRQHandler
  DEF_WEAK CAN2_TX_IRQHandler
  DEF_WEAK CAN2_RX0_IRQHandler
  DEF_WEAK CAN2_RX1_IRQHandler
  DEF_WEAK CAN2_SCE_IRQHandler
  DEF_WEAK OTG_FS_IRQHandler
  DEF_WEAK DMA2_Stream5_IRQHandler
  DEF_WEAK DMA2_Stream6_IRQHandler
  DEF_WEAK DMA2_Stream7_IRQHandler
  DEF_WEAK USART6_IRQHandler
  DEF_WEAK I2C3_EV_IRQHandler
  DEF_WEAK I2C3_ER_IRQHandler
  DEF_WEAK OTG_HS_EP1_OUT_IRQHandler
  DEF_WEAK OTG_HS_EP1_IN_IRQHandler
  DEF_WEAK OTG_HS_WKUP_IRQHandler
  DEF_WEAK OTG_HS_IRQHandler
  DEF_WEAK DCMI_IRQHandler
  DEF_WEAK HASH_RNG_IRQHandler
  DEF_WEAK FPU_IRQHandler
