#include "bsp_adc.h"
#include "board_c63a_hw11.h"

#define ADC_AVG_SAMPLES 32U

static ADC_HandleTypeDef g_hadc1;
static DMA_HandleTypeDef g_hdma_adc1;

/* Strictly in SRAM1/2 (.dma_buf) — NEVER CCMRAM! */
static OWT_DMA_BUF uint16_t g_adc_dma_buf[ADC_AVG_SAMPLES][2];

void bsp_adc_init(void) {
    __HAL_RCC_ADC1_CLK_ENABLE();
    __HAL_RCC_GPIOC_CLK_ENABLE();
    __HAL_RCC_DMA2_CLK_ENABLE();

    GPIO_InitTypeDef g = {0};
    g.Pin  = GPIO_PIN_2 | GPIO_PIN_3;
    g.Mode = GPIO_MODE_ANALOG;
    g.Pull = GPIO_NOPULL;
    HAL_GPIO_Init(GPIOC, &g);

    g_hdma_adc1.Instance                 = DMA2_Stream0;
    g_hdma_adc1.Init.Channel             = DMA_CHANNEL_0;
    g_hdma_adc1.Init.Direction           = DMA_PERIPH_TO_MEMORY;
    g_hdma_adc1.Init.PeriphInc           = DMA_PINC_DISABLE;
    g_hdma_adc1.Init.MemInc              = DMA_MINC_ENABLE;
    g_hdma_adc1.Init.PeriphDataAlignment = DMA_PDATAALIGN_HALFWORD;
    g_hdma_adc1.Init.MemDataAlignment    = DMA_MDATAALIGN_HALFWORD;
    g_hdma_adc1.Init.Mode                = DMA_CIRCULAR;
    g_hdma_adc1.Init.Priority            = DMA_PRIORITY_LOW;
    g_hdma_adc1.Init.FIFOMode            = DMA_FIFOMODE_DISABLE;
    HAL_DMA_Init(&g_hdma_adc1);
    __HAL_LINKDMA(&g_hadc1, DMA_Handle, g_hdma_adc1);

    g_hadc1.Instance                   = ADC1;
    g_hadc1.Init.ClockPrescaler        = ADC_CLOCK_SYNC_PCLK_DIV6; /* 84M / 6 = 14 MHz */
    g_hadc1.Init.Resolution            = ADC_RESOLUTION_12B;
    g_hadc1.Init.ScanConvMode          = ENABLE;
    g_hadc1.Init.ContinuousConvMode    = ENABLE;
    g_hadc1.Init.DiscontinuousConvMode = DISABLE;
    g_hadc1.Init.ExternalTrigConvEdge  = ADC_EXTERNALTRIGCONVEDGE_NONE;
    g_hadc1.Init.ExternalTrigConv      = ADC_SOFTWARE_START;
    g_hadc1.Init.DataAlign             = ADC_DATAALIGN_RIGHT;
    g_hadc1.Init.NbrOfConversion       = 2U;
    g_hadc1.Init.DMAContinuousRequests = ENABLE;
    g_hadc1.Init.EOCSelection          = ADC_EOC_SINGLE_CONV;
    HAL_ADC_Init(&g_hadc1);

    ADC_ChannelConfTypeDef ch = {0};
    ch.SamplingTime = ADC_SAMPLETIME_480CYCLES;
    ch.Channel      = ADC_CHANNEL_12; /* PC2: Battery voltage divider (11:1) */
    ch.Rank         = 1U;
    HAL_ADC_ConfigChannel(&g_hadc1, &ch);

    ch.Channel      = ADC_CHANNEL_13; /* PC3: Onboard potentiometer (diagnostic only) */
    ch.Rank         = 2U;
    HAL_ADC_ConfigChannel(&g_hadc1, &ch);

    HAL_ADC_Start_DMA(&g_hadc1, (uint32_t *)g_adc_dma_buf, ADC_AVG_SAMPLES * 2U);
}

static uint16_t adc_avg_channel(uint8_t ch) {
    uint32_t sum = 0U;
    for (uint32_t i = 0U; i < ADC_AVG_SAMPLES; i++) {
        sum += g_adc_dma_buf[i][ch];
    }
    return (uint16_t)(sum / ADC_AVG_SAMPLES);
}

uint16_t bsp_adc_get_vbat_raw(void) {
    return adc_avg_channel(0U);
}

uint16_t bsp_adc_get_pot_raw(void) {
    return adc_avg_channel(1U);
}

uint16_t bsp_adc_get_battery_mv(float volt_scale) {
    /* Hardware divider: V_bat = (ADC / 4095) * 3.3V * 11 = ADC * 36300 / 4095 mV */
    float raw = (float)bsp_adc_get_vbat_raw();
    float mv  = raw * (36300.0f / 4095.0f) * volt_scale;
    if (mv < 0.0f) mv = 0.0f;
    if (mv > 65000.0f) mv = 65000.0f;
    return (uint16_t)(mv + 0.5f);
}
