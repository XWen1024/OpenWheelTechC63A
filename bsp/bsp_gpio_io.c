#include "bsp_gpio_io.h"
#include "board_c63a_hw11.h"

static TIM_HandleTypeDef g_htim9;
static TIM_HandleTypeDef g_htim11;

static volatile uint8_t  g_estop_active_lvl = 1U;
static volatile bool     g_estop_irq_latched = false;
static bool              g_estop_debounced = false;
static uint32_t          g_estop_change_ms = 0U;
static bool              g_estop_last_sample = false;

/* User key state machine (single / double / long 1.2s) */
static bool     g_key_down = false;
static uint32_t g_key_down_ms = 0U;
static bool     g_key_long_fired = false;
static uint8_t  g_key_click_cnt = 0U;
static uint32_t g_key_last_up_ms = 0U;

void bsp_gpio_init(uint8_t estop_active_level) {
    g_estop_active_lvl = estop_active_level ? 1U : 0U;

    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();
    __HAL_RCC_GPIOC_CLK_ENABLE();
    __HAL_RCC_GPIOD_CLK_ENABLE();
    __HAL_RCC_GPIOE_CLK_ENABLE();
    __HAL_RCC_SYSCFG_CLK_ENABLE();

    GPIO_InitTypeDef g = {0};

    /* Hardware Version Bits: PC12, PD6, PD7 (pull-up) */
    g.Mode = GPIO_MODE_INPUT;
    g.Pull = GPIO_PULLUP;
    g.Pin  = OWT_VER0_PIN;
    HAL_GPIO_Init(OWT_VER0_PORT, &g);
    g.Pin  = OWT_VER1_PIN | OWT_VER2_PIN;
    HAL_GPIO_Init(OWT_VER1_PORT, &g);

    /* UserKey (PD3) + Extension Safety IO (PD12..15) */
    g.Pin  = OWT_KEY_PIN | OWT_EXT_IO_PINS;
    HAL_GPIO_Init(GPIOD, &g);

    /* Buzzer (PD4) & Blue LED (PD5) — default OFF */
    HAL_GPIO_WritePin(GPIOD, OWT_BUZZ_PIN | OWT_LED_PIN, GPIO_PIN_RESET);
    g.Mode  = GPIO_MODE_OUTPUT_PP;
    g.Pull  = GPIO_NOPULL;
    g.Speed = GPIO_SPEED_FREQ_LOW;
    g.Pin   = OWT_BUZZ_PIN | OWT_LED_PIN;
    HAL_GPIO_Init(GPIOD, &g);

    /* Hardware E-Stop on PE0: Input Pull-Up + EXTI0 dual-edge */
    g.Mode = GPIO_MODE_IT_RISING_FALLING;
    g.Pull = GPIO_PULLUP;
    g.Pin  = OWT_ESTOP_PIN;
    HAL_GPIO_Init(OWT_ESTOP_PORT, &g);

    uint8_t raw = bsp_read_estop_raw_pin();
    g_estop_debounced   = (raw == g_estop_active_lvl);
    g_estop_last_sample = g_estop_debounced;

    HAL_NVIC_SetPriority(EXTI0_IRQn, OWT_PRIO_ESTOP, 0U);
    HAL_NVIC_EnableIRQ(EXTI0_IRQn);

    /* 24V RGB Strip PWM: TIM9 CH1(PE5=B) / CH2(PE6=R), TIM11 CH1(PB9=G) @ 100 Hz */
    __HAL_RCC_TIM9_CLK_ENABLE();
    __HAL_RCC_TIM11_CLK_ENABLE();

    g.Mode      = GPIO_MODE_AF_PP;
    g.Pull      = GPIO_NOPULL;
    g.Speed     = GPIO_SPEED_FREQ_LOW;
    g.Alternate = GPIO_AF3_TIM9;
    g.Pin       = OWT_RGB_B_PIN | OWT_RGB_R_PIN;
    HAL_GPIO_Init(GPIOE, &g);

    g.Alternate = GPIO_AF3_TIM11;
    g.Pin       = OWT_RGB_G_PIN;
    HAL_GPIO_Init(GPIOB, &g);

    g_htim9.Instance           = TIM9;
    g_htim9.Init.Prescaler     = 6588U; /* 168 MHz / 6589 / 255 = 100.0 Hz */
    g_htim9.Init.CounterMode   = TIM_COUNTERMODE_UP;
    g_htim9.Init.Period        = 254U;
    g_htim9.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
    HAL_TIM_PWM_Init(&g_htim9);

    TIM_OC_InitTypeDef oc = {0};
    oc.OCMode     = TIM_OCMODE_PWM1;
    oc.Pulse      = 0U;
    oc.OCPolarity = TIM_OCPOLARITY_HIGH;
    HAL_TIM_PWM_ConfigChannel(&g_htim9, &oc, TIM_CHANNEL_1);
    HAL_TIM_PWM_ConfigChannel(&g_htim9, &oc, TIM_CHANNEL_2);
    HAL_TIM_PWM_Start(&g_htim9, TIM_CHANNEL_1);
    HAL_TIM_PWM_Start(&g_htim9, TIM_CHANNEL_2);

    g_htim11.Instance           = TIM11;
    g_htim11.Init.Prescaler     = 6588U;
    g_htim11.Init.CounterMode   = TIM_COUNTERMODE_UP;
    g_htim11.Init.Period        = 254U;
    g_htim11.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
    HAL_TIM_PWM_Init(&g_htim11);
    HAL_TIM_PWM_ConfigChannel(&g_htim11, &oc, TIM_CHANNEL_1);
    HAL_TIM_PWM_Start(&g_htim11, TIM_CHANNEL_1);
}

void bsp_gpio_set_estop_active_level(uint8_t level) {
    g_estop_active_lvl = level ? 1U : 0U;
    bool cur = (bsp_read_estop_raw_pin() == g_estop_active_lvl);
    g_estop_debounced   = cur;
    g_estop_last_sample = cur;
}

uint8_t bsp_read_hw_version_bits(void) {
    uint8_t v = 0U;
    if (HAL_GPIO_ReadPin(OWT_VER0_PORT, OWT_VER0_PIN) == GPIO_PIN_SET) v |= 1U;
    if (HAL_GPIO_ReadPin(OWT_VER1_PORT, OWT_VER1_PIN) == GPIO_PIN_SET) v |= 2U;
    if (HAL_GPIO_ReadPin(OWT_VER2_PORT, OWT_VER2_PIN) == GPIO_PIN_SET) v |= 4U;
    return v;
}

uint8_t bsp_read_estop_raw_pin(void) {
    return (HAL_GPIO_ReadPin(OWT_ESTOP_PORT, OWT_ESTOP_PIN) == GPIO_PIN_SET) ? 1U : 0U;
}

/* EXTI0 ISR: ONLY fire immediate emergency stop on active edge (ignores release edge!) */
void bsp_estop_exti0_isr(void) {
    if (__HAL_GPIO_EXTI_GET_IT(OWT_ESTOP_PIN) != RESET) {
        __HAL_GPIO_EXTI_CLEAR_IT(OWT_ESTOP_PIN);
        uint8_t raw = bsp_read_estop_raw_pin();
        if (raw == g_estop_active_lvl) {
            g_estop_irq_latched = true;
        }
    }
}

bool bsp_estop_irq_triggered_consume(void) {
    if (g_estop_irq_latched) {
        g_estop_irq_latched = false;
        return true;
    }
    return false;
}

bool bsp_estop_debounced_active(uint32_t now_ms) {
    bool sample = (bsp_read_estop_raw_pin() == g_estop_active_lvl);
    if (sample != g_estop_last_sample) {
        g_estop_last_sample = sample;
        g_estop_change_ms = now_ms;
    } else if ((now_ms - g_estop_change_ms) >= 5U) {
        g_estop_debounced = sample;
    }
    return g_estop_debounced;
}

uint8_t bsp_read_ext_safety_io_mask(void) {
    uint8_t m = 0U;
    if (HAL_GPIO_ReadPin(GPIOD, GPIO_PIN_12) == GPIO_PIN_RESET) m |= (1U << 0);
    if (HAL_GPIO_ReadPin(GPIOD, GPIO_PIN_13) == GPIO_PIN_RESET) m |= (1U << 1);
    if (HAL_GPIO_ReadPin(GPIOD, GPIO_PIN_14) == GPIO_PIN_RESET) m |= (1U << 2);
    if (HAL_GPIO_ReadPin(GPIOD, GPIO_PIN_15) == GPIO_PIN_RESET) m |= (1U << 3);
    return m;
}

owt_key_event_t bsp_key_poll(uint32_t now_ms) {
    bool down = (HAL_GPIO_ReadPin(OWT_KEY_PORT, OWT_KEY_PIN) == GPIO_PIN_RESET);
    owt_key_event_t ev = OWT_KEY_EVENT_NONE;

    if (down && !g_key_down) {
        g_key_down = true;
        g_key_down_ms = now_ms;
        g_key_long_fired = false;
    } else if (down && g_key_down) {
        if (!g_key_long_fired && (now_ms - g_key_down_ms) >= 1200U) {
            g_key_long_fired = true;
            g_key_click_cnt = 0U;
            ev = OWT_KEY_EVENT_LONG;
        }
    } else if (!down && g_key_down) {
        g_key_down = false;
        uint32_t held = now_ms - g_key_down_ms;
        if (!g_key_long_fired && held >= 25U) {
            g_key_click_cnt++;
            g_key_last_up_ms = now_ms;
            if (g_key_click_cnt >= 2U) {
                g_key_click_cnt = 0U;
                ev = OWT_KEY_EVENT_DOUBLE;
            }
        }
    }

    if (g_key_click_cnt == 1U && !g_key_down && (now_ms - g_key_last_up_ms) >= 260U) {
        g_key_click_cnt = 0U;
        ev = OWT_KEY_EVENT_SINGLE;
    }
    return ev;
}

void bsp_led_set(bool on) {
    HAL_GPIO_WritePin(OWT_LED_PORT, OWT_LED_PIN, on ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

void bsp_led_toggle(void) {
    HAL_GPIO_TogglePin(OWT_LED_PORT, OWT_LED_PIN);
}

void bsp_buzzer_set(bool on) {
    HAL_GPIO_WritePin(OWT_BUZZ_PORT, OWT_BUZZ_PIN, on ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

void bsp_rgb_set(uint8_t r, uint8_t g, uint8_t b) {
    __HAL_TIM_SET_COMPARE(&g_htim9,  TIM_CHANNEL_1, (uint32_t)b * 254U / 255U);
    __HAL_TIM_SET_COMPARE(&g_htim9,  TIM_CHANNEL_2, (uint32_t)r * 254U / 255U);
    __HAL_TIM_SET_COMPARE(&g_htim11, TIM_CHANNEL_1, (uint32_t)g * 254U / 255U);
}
