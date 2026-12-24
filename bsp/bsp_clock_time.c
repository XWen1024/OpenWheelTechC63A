#include "bsp_clock_time.h"
#include "board_c63a_hw11.h"

void bsp_clock_init(void) {
    RCC_OscInitTypeDef osc = {0};
    RCC_ClkInitTypeDef clk = {0};

    __HAL_RCC_PWR_CLK_ENABLE();
    __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

    /* Official rated 168 MHz from 8 MHz HSE (NO silicon overclocking!)
     * VCO_IN = 8/4 = 2 MHz; VCO_OUT = 2*168 = 336 MHz;
     * SYSCLK = 336/2 = 168 MHz; USB OTG FS = 336/7 = 48.000 MHz exact */
    osc.OscillatorType = RCC_OSCILLATORTYPE_HSE;
    osc.HSEState       = RCC_HSE_ON;
    osc.PLL.PLLState   = RCC_PLL_ON;
    osc.PLL.PLLSource  = RCC_PLLSOURCE_HSE;
    osc.PLL.PLLM       = 4U;
    osc.PLL.PLLN       = 168U;
    osc.PLL.PLLP       = RCC_PLLP_DIV2;
    osc.PLL.PLLQ       = 7U;
    if (HAL_RCC_OscConfig(&osc) != HAL_OK) {
        Error_Handler();
    }

    clk.ClockType      = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK |
                         RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2;
    clk.SYSCLKSource   = RCC_SYSCLKSOURCE_PLLCLK;
    clk.AHBCLKDivider  = RCC_SYSCLK_DIV1;  /* HCLK  = 168 MHz */
    clk.APB1CLKDivider = RCC_HCLK_DIV4;    /* PCLK1 =  42 MHz (TIM2..7 = 84 MHz) */
    clk.APB2CLKDivider = RCC_HCLK_DIV2;    /* PCLK2 =  84 MHz (TIM9/11 = 168 MHz) */
    if (HAL_RCC_ClockConfig(&clk, FLASH_LATENCY_5) != HAL_OK) {
        Error_Handler();
    }

    /* Enable Flash ART accelerator (Prefetch + I-Cache + D-Cache) */
    __HAL_FLASH_PREFETCH_BUFFER_ENABLE();
    __HAL_FLASH_INSTRUCTION_CACHE_ENABLE();
    __HAL_FLASH_DATA_CACHE_ENABLE();

    /* Enable DWT CYCCNT (168 MHz cycle counter for sub-us profiling) */
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0U;
    DWT->CTRL  |= DWT_CTRL_CYCCNTENA_Msk;

    /* Configure free-running 32-bit TIM5 at exact 1 MHz (1 us resolution, 71.5 min wrap) */
    __HAL_RCC_TIM5_CLK_ENABLE();
    TIM5->CR1  = 0U;
    TIM5->PSC  = 83U; /* 84 MHz / (83 + 1) = 1.000 MHz */
    TIM5->ARR  = 0xFFFFFFFFUL;
    TIM5->CNT  = 0U;
    TIM5->EGR  = TIM_EGR_UG;
    TIM5->CR1  = TIM_CR1_CEN;

    HAL_NVIC_SetPriority(SysTick_IRQn, OWT_PRIO_SYSTICK, 0U);
}

uint32_t bsp_millis(void) {
    return HAL_GetTick();
}

uint32_t bsp_micros(void) {
    return TIM5->CNT;
}

uint32_t bsp_cycles(void) {
    return DWT->CYCCNT;
}

void bsp_delay_us(uint32_t us) {
    uint32_t start = TIM5->CNT;
    while ((uint32_t)(TIM5->CNT - start) < us) {
        __NOP();
    }
}

void bsp_delay_ms(uint32_t ms) {
    HAL_Delay(ms);
}

void Error_Handler(void) {
    __disable_irq();
    /* Let IWDG recover cleanly if running, else spin */
    while (1) {
        __NOP();
    }
}
