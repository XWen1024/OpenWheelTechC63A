#include "bsp_i2c_imu.h"
#include "board_c63a_hw11.h"
#include "bsp_clock_time.h"

/* Hardware I2C1 on PB6 (SCL) / PB7 (SDA), 400 kHz Fast Mode, Open-Drain + Pull-Up.
 * Strictly bounded microsecond timeouts — a detached or hung IMU NEVER stalls control! */
#define I2C_EV_TIMEOUT_US   600U
#define I2C_BUSY_TIMEOUT_US 800U

static uint32_t g_i2c_errors = 0U;
static uint32_t g_i2c_recovers = 0U;
static uint8_t  g_consec_errors = 0U;

static void i2c1_hw_config(void) {
    __HAL_RCC_GPIOB_CLK_ENABLE();
    __HAL_RCC_I2C1_CLK_ENABLE();

    GPIO_InitTypeDef g = {0};
    g.Pin       = OWT_IMU_SCL_PIN | OWT_IMU_SDA_PIN;
    g.Mode      = GPIO_MODE_AF_OD;
    g.Pull      = GPIO_PULLUP;
    g.Speed     = GPIO_SPEED_FREQ_VERY_HIGH;
    g.Alternate = GPIO_AF4_I2C1;
    HAL_GPIO_Init(OWT_IMU_I2C_PORT, &g);

    /* Software reset I2C1 peripheral */
    I2C1->CR1 = I2C_CR1_SWRST;
    bsp_delay_us(5U);
    I2C1->CR1 = 0U;

    /* PCLK1 = 42 MHz -> CR2 = 42, Fast Mode 400 kHz: DUTY=0 (Tlow/Thigh=2),
     * CCR = 42,000,000 / (3 * 400,000) = 35; TRISE = (300ns / 23.8ns) + 1 = 13 */
    I2C1->CR2   = 42U;
    I2C1->CCR   = I2C_CCR_FS | 35U;
    I2C1->TRISE = 13U;
    I2C1->CR1   = I2C_CR1_PE;
}

/* 9-clock SCL bus deadlock release per UM10204 §3.1.16 */
void bsp_i2c_imu_recover(void) {
    g_i2c_recovers++;
    __HAL_RCC_GPIOB_CLK_ENABLE();
    I2C1->CR1 &= ~I2C_CR1_PE;

    GPIO_InitTypeDef g = {0};
    g.Pin   = OWT_IMU_SCL_PIN | OWT_IMU_SDA_PIN;
    g.Mode  = GPIO_MODE_OUTPUT_OD;
    g.Pull  = GPIO_PULLUP;
    g.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(OWT_IMU_I2C_PORT, &g);

    HAL_GPIO_WritePin(OWT_IMU_I2C_PORT, OWT_IMU_SCL_PIN | OWT_IMU_SDA_PIN, GPIO_PIN_SET);
    bsp_delay_us(5U);

    for (uint8_t i = 0U; i < 9U; i++) {
        if (HAL_GPIO_ReadPin(OWT_IMU_I2C_PORT, OWT_IMU_SDA_PIN) == GPIO_PIN_SET) {
            break;
        }
        HAL_GPIO_WritePin(OWT_IMU_I2C_PORT, OWT_IMU_SCL_PIN, GPIO_PIN_RESET);
        bsp_delay_us(5U);
        HAL_GPIO_WritePin(OWT_IMU_I2C_PORT, OWT_IMU_SCL_PIN, GPIO_PIN_SET);
        bsp_delay_us(5U);
    }

    /* Emit STOP condition: SDA low -> SCL high -> SDA high */
    HAL_GPIO_WritePin(OWT_IMU_I2C_PORT, OWT_IMU_SDA_PIN, GPIO_PIN_RESET);
    bsp_delay_us(5U);
    HAL_GPIO_WritePin(OWT_IMU_I2C_PORT, OWT_IMU_SCL_PIN, GPIO_PIN_SET);
    bsp_delay_us(5U);
    HAL_GPIO_WritePin(OWT_IMU_I2C_PORT, OWT_IMU_SDA_PIN, GPIO_PIN_SET);
    bsp_delay_us(5U);

    i2c1_hw_config();
}

void bsp_i2c_imu_init(void) {
    g_i2c_errors = 0U;
    g_i2c_recovers = 0U;
    g_consec_errors = 0U;
    bsp_i2c_imu_recover();
    g_i2c_recovers = 0U; /* Don't count normal boot init as recovery fault */
}

static bool wait_sr1_flag(uint32_t flag, uint32_t timeout_us) {
    uint32_t t0 = bsp_micros();
    while ((I2C1->SR1 & flag) == 0U) {
        if ((I2C1->SR1 & (I2C_SR1_AF | I2C_SR1_BERR | I2C_SR1_ARLO)) != 0U) {
            return false;
        }
        if ((bsp_micros() - t0) >= timeout_us) {
            return false;
        }
    }
    return true;
}

static bool wait_not_busy(void) {
    uint32_t t0 = bsp_micros();
    while ((I2C1->SR2 & I2C_SR2_BUSY) != 0U) {
        if ((bsp_micros() - t0) >= I2C_BUSY_TIMEOUT_US) {
            return false;
        }
    }
    return true;
}

static void on_i2c_fail(void) {
    I2C1->CR1 |= I2C_CR1_STOP;
    I2C1->SR1 &= ~(I2C_SR1_AF | I2C_SR1_BERR | I2C_SR1_ARLO | I2C_SR1_OVR);
    g_i2c_errors++;
    g_consec_errors++;
    if (g_consec_errors >= 3U) {
        g_consec_errors = 0U;
        bsp_i2c_imu_recover();
    }
}

bool bsp_i2c_imu_write_reg(uint8_t dev7, uint8_t reg, uint8_t val) {
    if (!wait_not_busy()) {
        on_i2c_fail();
        return false;
    }

    I2C1->CR1 &= ~I2C_CR1_POS;
    I2C1->CR1 |= I2C_CR1_START;
    if (!wait_sr1_flag(I2C_SR1_SB, I2C_EV_TIMEOUT_US)) { on_i2c_fail(); return false; }

    I2C1->DR = (uint32_t)(dev7 << 1);
    if (!wait_sr1_flag(I2C_SR1_ADDR, I2C_EV_TIMEOUT_US)) { on_i2c_fail(); return false; }
    (void)I2C1->SR1;
    (void)I2C1->SR2;

    if (!wait_sr1_flag(I2C_SR1_TXE, I2C_EV_TIMEOUT_US)) { on_i2c_fail(); return false; }
    I2C1->DR = reg;

    if (!wait_sr1_flag(I2C_SR1_TXE, I2C_EV_TIMEOUT_US)) { on_i2c_fail(); return false; }
    I2C1->DR = val;

    if (!wait_sr1_flag(I2C_SR1_BTF, I2C_EV_TIMEOUT_US)) { on_i2c_fail(); return false; }
    I2C1->CR1 |= I2C_CR1_STOP;

    g_consec_errors = 0U;
    return true;
}

bool bsp_i2c_imu_read_regs(uint8_t dev7, uint8_t reg, uint8_t *dst, size_t len) {
    if (!dst || len == 0U) return false;
    if (!wait_not_busy()) {
        on_i2c_fail();
        return false;
    }

    /* Phase 1: Write register address */
    I2C1->CR1 &= ~I2C_CR1_POS;
    I2C1->CR1 |= I2C_CR1_ACK | I2C_CR1_START;
    if (!wait_sr1_flag(I2C_SR1_SB, I2C_EV_TIMEOUT_US)) { on_i2c_fail(); return false; }

    I2C1->DR = (uint32_t)(dev7 << 1);
    if (!wait_sr1_flag(I2C_SR1_ADDR, I2C_EV_TIMEOUT_US)) { on_i2c_fail(); return false; }
    (void)I2C1->SR1;
    (void)I2C1->SR2;

    if (!wait_sr1_flag(I2C_SR1_TXE, I2C_EV_TIMEOUT_US)) { on_i2c_fail(); return false; }
    I2C1->DR = reg;
    if (!wait_sr1_flag(I2C_SR1_BTF, I2C_EV_TIMEOUT_US)) { on_i2c_fail(); return false; }

    /* Phase 2: Repeated START + Read per RM0090 §27.3.3 */
    I2C1->CR1 |= I2C_CR1_START;
    if (!wait_sr1_flag(I2C_SR1_SB, I2C_EV_TIMEOUT_US)) { on_i2c_fail(); return false; }

    I2C1->DR = (uint32_t)((dev7 << 1) | 1U);
    if (!wait_sr1_flag(I2C_SR1_ADDR, I2C_EV_TIMEOUT_US)) { on_i2c_fail(); return false; }

    if (len == 1U) {
        I2C1->CR1 &= ~I2C_CR1_ACK;
        __disable_irq();
        (void)I2C1->SR1;
        (void)I2C1->SR2;
        I2C1->CR1 |= I2C_CR1_STOP;
        __enable_irq();

        if (!wait_sr1_flag(I2C_SR1_RXNE, I2C_EV_TIMEOUT_US)) { on_i2c_fail(); return false; }
        dst[0] = (uint8_t)I2C1->DR;
    } else if (len == 2U) {
        I2C1->CR1 &= ~I2C_CR1_ACK;
        I2C1->CR1 |= I2C_CR1_POS;
        __disable_irq();
        (void)I2C1->SR1;
        (void)I2C1->SR2;
        __enable_irq();

        if (!wait_sr1_flag(I2C_SR1_BTF, I2C_EV_TIMEOUT_US)) {
            I2C1->CR1 &= ~I2C_CR1_POS;
            on_i2c_fail();
            return false;
        }
        __disable_irq();
        I2C1->CR1 |= I2C_CR1_STOP;
        dst[0] = (uint8_t)I2C1->DR;
        __enable_irq();
        dst[1] = (uint8_t)I2C1->DR;
        I2C1->CR1 &= ~I2C_CR1_POS;
    } else {
        (void)I2C1->SR1;
        (void)I2C1->SR2;
        size_t i = 0U;
        while (i + 3U < len) {
            if (!wait_sr1_flag(I2C_SR1_RXNE, I2C_EV_TIMEOUT_US)) { on_i2c_fail(); return false; }
            dst[i++] = (uint8_t)I2C1->DR;
        }
        /* Last 3 bytes: wait BTF (N-2 in DR, N-1 in shift reg), clear ACK, read N-2 */
        if (!wait_sr1_flag(I2C_SR1_BTF, I2C_EV_TIMEOUT_US)) { on_i2c_fail(); return false; }
        I2C1->CR1 &= ~I2C_CR1_ACK;
        dst[i++] = (uint8_t)I2C1->DR;

        /* Wait BTF (N-1 in DR, N in shift reg), set STOP, read N-1 and N */
        if (!wait_sr1_flag(I2C_SR1_BTF, I2C_EV_TIMEOUT_US)) { on_i2c_fail(); return false; }
        __disable_irq();
        I2C1->CR1 |= I2C_CR1_STOP;
        dst[i++] = (uint8_t)I2C1->DR;
        __enable_irq();
        dst[i++] = (uint8_t)I2C1->DR;
    }

    g_consec_errors = 0U;
    return true;
}

uint32_t bsp_i2c_imu_error_count(void) {
    return g_i2c_errors;
}

uint32_t bsp_i2c_imu_recover_count(void) {
    return g_i2c_recovers;
}
