#include "bsp_uart_dma.h"
#include "board_c63a_hw11.h"
#include "spsc_ring.h"
#include <string.h>

#define UART4_RX_DMA_SZ   512U
#define UART4_TX_BUF_SZ   128U
#define USART1_RX_DMA_SZ  512U
#define USART1_TX_RING_SZ 4096U
#define USART1_TX_DMA_SZ  256U

static UART_HandleTypeDef g_huart4;
static UART_HandleTypeDef g_huart1;
static DMA_HandleTypeDef  g_hdma_u4_rx;
static DMA_HandleTypeDef  g_hdma_u4_tx;
static DMA_HandleTypeDef  g_hdma_u1_rx;
static DMA_HandleTypeDef  g_hdma_u1_tx;

/* Strictly placed in SRAM1/2 (.dma_buf) — NEVER CCMRAM! */
static OWT_DMA_BUF uint8_t g_u4_rx_dma[UART4_RX_DMA_SZ];
static OWT_DMA_BUF uint8_t g_u4_tx_dma[UART4_TX_BUF_SZ];
static OWT_DMA_BUF uint8_t g_u1_rx_dma[USART1_RX_DMA_SZ];
static OWT_DMA_BUF uint8_t g_u1_tx_dma[USART1_TX_DMA_SZ];

static uint8_t g_u1_tx_ring_storage[USART1_TX_RING_SZ];
static owt_spsc_ring_t g_u1_tx_ring;

static volatile uint16_t g_u4_rx_rd = 0U;
static volatile uint16_t g_u1_rx_rd = 0U;
static volatile bool     g_u4_tx_busy = false;
static volatile bool     g_u1_tx_busy = false;
static volatile uint32_t g_u4_err_cnt = 0U;
static volatile uint32_t g_u1_err_cnt = 0U;
static uint32_t          g_u1_baud = 115200U;

static void init_uart4(uint32_t baud) {
    __HAL_RCC_UART4_CLK_ENABLE();
    __HAL_RCC_GPIOC_CLK_ENABLE();
    __HAL_RCC_DMA1_CLK_ENABLE();

    GPIO_InitTypeDef g = {0};
    g.Pin       = GPIO_PIN_10 | GPIO_PIN_11;
    g.Mode      = GPIO_MODE_AF_PP;
    g.Pull      = GPIO_PULLUP;
    g.Speed     = GPIO_SPEED_FREQ_VERY_HIGH;
    g.Alternate = GPIO_AF8_UART4;
    HAL_GPIO_Init(GPIOC, &g);

    g_huart4.Instance          = UART4;
    g_huart4.Init.BaudRate     = baud;
    g_huart4.Init.WordLength   = UART_WORDLENGTH_8B;
    g_huart4.Init.StopBits     = UART_STOPBITS_1;
    g_huart4.Init.Parity       = UART_PARITY_NONE;
    g_huart4.Init.Mode         = UART_MODE_TX_RX;
    g_huart4.Init.HwFlowCtl    = UART_HWCONTROL_NONE;
    g_huart4.Init.OverSampling = UART_OVERSAMPLING_16;
    HAL_UART_Init(&g_huart4);

    /* DMA1_Stream2 Ch4 = UART4_RX Circular */
    g_hdma_u4_rx.Instance                 = DMA1_Stream2;
    g_hdma_u4_rx.Init.Channel             = DMA_CHANNEL_4;
    g_hdma_u4_rx.Init.Direction           = DMA_PERIPH_TO_MEMORY;
    g_hdma_u4_rx.Init.PeriphInc           = DMA_PINC_DISABLE;
    g_hdma_u4_rx.Init.MemInc              = DMA_MINC_ENABLE;
    g_hdma_u4_rx.Init.PeriphDataAlignment = DMA_PDATAALIGN_BYTE;
    g_hdma_u4_rx.Init.MemDataAlignment    = DMA_MDATAALIGN_BYTE;
    g_hdma_u4_rx.Init.Mode                = DMA_CIRCULAR;
    g_hdma_u4_rx.Init.Priority            = DMA_PRIORITY_HIGH;
    g_hdma_u4_rx.Init.FIFOMode            = DMA_FIFOMODE_DISABLE;
    HAL_DMA_Init(&g_hdma_u4_rx);
    __HAL_LINKDMA(&g_huart4, hdmarx, g_hdma_u4_rx);

    /* DMA1_Stream4 Ch4 = UART4_TX Normal */
    g_hdma_u4_tx.Instance                 = DMA1_Stream4;
    g_hdma_u4_tx.Init.Channel             = DMA_CHANNEL_4;
    g_hdma_u4_tx.Init.Direction           = DMA_MEMORY_TO_PERIPH;
    g_hdma_u4_tx.Init.PeriphInc           = DMA_PINC_DISABLE;
    g_hdma_u4_tx.Init.MemInc              = DMA_MINC_ENABLE;
    g_hdma_u4_tx.Init.PeriphDataAlignment = DMA_PDATAALIGN_BYTE;
    g_hdma_u4_tx.Init.MemDataAlignment    = DMA_MDATAALIGN_BYTE;
    g_hdma_u4_tx.Init.Mode                = DMA_NORMAL;
    g_hdma_u4_tx.Init.Priority            = DMA_PRIORITY_MEDIUM;
    g_hdma_u4_tx.Init.FIFOMode            = DMA_FIFOMODE_DISABLE;
    HAL_DMA_Init(&g_hdma_u4_tx);
    __HAL_LINKDMA(&g_huart4, hdmatx, g_hdma_u4_tx);

    HAL_NVIC_SetPriority(DMA1_Stream2_IRQn, OWT_PRIO_UART, 0U);
    HAL_NVIC_EnableIRQ(DMA1_Stream2_IRQn);
    HAL_NVIC_SetPriority(DMA1_Stream4_IRQn, OWT_PRIO_UART, 0U);
    HAL_NVIC_EnableIRQ(DMA1_Stream4_IRQn);
    HAL_NVIC_SetPriority(UART4_IRQn, OWT_PRIO_UART, 0U);
    HAL_NVIC_EnableIRQ(UART4_IRQn);

    g_u4_rx_rd = 0U;
    HAL_UART_Receive_DMA(&g_huart4, g_u4_rx_dma, UART4_RX_DMA_SZ);
    __HAL_UART_ENABLE_IT(&g_huart4, UART_IT_IDLE);
}

static void init_usart1(uint32_t baud) {
    g_u1_baud = baud;
    __HAL_RCC_USART1_CLK_ENABLE();
    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_DMA2_CLK_ENABLE();

    GPIO_InitTypeDef g = {0};
    g.Pin       = GPIO_PIN_9 | GPIO_PIN_10;
    g.Mode      = GPIO_MODE_AF_PP;
    g.Pull      = GPIO_PULLUP;
    g.Speed     = GPIO_SPEED_FREQ_VERY_HIGH;
    g.Alternate = GPIO_AF7_USART1;
    HAL_GPIO_Init(GPIOA, &g);

    g_huart1.Instance          = USART1;
    g_huart1.Init.BaudRate     = baud;
    g_huart1.Init.WordLength   = UART_WORDLENGTH_8B;
    g_huart1.Init.StopBits     = UART_STOPBITS_1;
    g_huart1.Init.Parity       = UART_PARITY_NONE;
    g_huart1.Init.Mode         = UART_MODE_TX_RX;
    g_huart1.Init.HwFlowCtl    = UART_HWCONTROL_NONE;
    g_huart1.Init.OverSampling = UART_OVERSAMPLING_16;
    HAL_UART_Init(&g_huart1);

    /* DMA2_Stream5 Ch4 = USART1_RX Circular */
    g_hdma_u1_rx.Instance                 = DMA2_Stream5;
    g_hdma_u1_rx.Init.Channel             = DMA_CHANNEL_4;
    g_hdma_u1_rx.Init.Direction           = DMA_PERIPH_TO_MEMORY;
    g_hdma_u1_rx.Init.PeriphInc           = DMA_PINC_DISABLE;
    g_hdma_u1_rx.Init.MemInc              = DMA_MINC_ENABLE;
    g_hdma_u1_rx.Init.PeriphDataAlignment = DMA_PDATAALIGN_BYTE;
    g_hdma_u1_rx.Init.MemDataAlignment    = DMA_MDATAALIGN_BYTE;
    g_hdma_u1_rx.Init.Mode                = DMA_CIRCULAR;
    g_hdma_u1_rx.Init.Priority            = DMA_PRIORITY_MEDIUM;
    g_hdma_u1_rx.Init.FIFOMode            = DMA_FIFOMODE_DISABLE;
    HAL_DMA_Init(&g_hdma_u1_rx);
    __HAL_LINKDMA(&g_huart1, hdmarx, g_hdma_u1_rx);

    /* DMA2_Stream7 Ch4 = USART1_TX Normal */
    g_hdma_u1_tx.Instance                 = DMA2_Stream7;
    g_hdma_u1_tx.Init.Channel             = DMA_CHANNEL_4;
    g_hdma_u1_tx.Init.Direction           = DMA_MEMORY_TO_PERIPH;
    g_hdma_u1_tx.Init.PeriphInc           = DMA_PINC_DISABLE;
    g_hdma_u1_tx.Init.MemInc              = DMA_MINC_ENABLE;
    g_hdma_u1_tx.Init.PeriphDataAlignment = DMA_PDATAALIGN_BYTE;
    g_hdma_u1_tx.Init.MemDataAlignment    = DMA_MDATAALIGN_BYTE;
    g_hdma_u1_tx.Init.Mode                = DMA_NORMAL;
    g_hdma_u1_tx.Init.Priority            = DMA_PRIORITY_LOW;
    g_hdma_u1_tx.Init.FIFOMode            = DMA_FIFOMODE_DISABLE;
    HAL_DMA_Init(&g_hdma_u1_tx);
    __HAL_LINKDMA(&g_huart1, hdmatx, g_hdma_u1_tx);

    HAL_NVIC_SetPriority(DMA2_Stream5_IRQn, OWT_PRIO_UART, 0U);
    HAL_NVIC_EnableIRQ(DMA2_Stream5_IRQn);
    HAL_NVIC_SetPriority(DMA2_Stream7_IRQn, OWT_PRIO_UART, 0U);
    HAL_NVIC_EnableIRQ(DMA2_Stream7_IRQn);
    HAL_NVIC_SetPriority(USART1_IRQn, OWT_PRIO_UART, 0U);
    HAL_NVIC_EnableIRQ(USART1_IRQn);

    owt_ring_init(&g_u1_tx_ring, g_u1_tx_ring_storage, USART1_TX_RING_SZ);
    g_u1_rx_rd = 0U;
    HAL_UART_Receive_DMA(&g_huart1, g_u1_rx_dma, USART1_RX_DMA_SZ);
    __HAL_UART_ENABLE_IT(&g_huart1, UART_IT_IDLE);
}

void bsp_uarts_init(uint32_t uart4_baud, uint32_t usart1_baud) {
    init_uart4(uart4_baud);
    init_usart1(usart1_baud);
}

static uint32_t drain_circular_dma(const uint8_t *dma_buf, uint16_t dma_sz,
                                   uint16_t dma_ndtr, volatile uint16_t *rd_ptr,
                                   uint8_t *dst, uint32_t max_len) {
    uint16_t wr = (uint16_t)((dma_sz - dma_ndtr) % dma_sz);
    uint16_t rd = *rd_ptr;
    uint32_t cnt = 0U;
    while (rd != wr && cnt < max_len) {
        dst[cnt++] = dma_buf[rd];
        rd = (uint16_t)((rd + 1U) % dma_sz);
    }
    *rd_ptr = rd;
    return cnt;
}

uint32_t bsp_uart4_read(uint8_t *dst, uint32_t max_len) {
    return drain_circular_dma(g_u4_rx_dma, UART4_RX_DMA_SZ,
                              (uint16_t)__HAL_DMA_GET_COUNTER(&g_hdma_u4_rx),
                              &g_u4_rx_rd, dst, max_len);
}

bool bsp_uart4_send_dma(const uint8_t *data, uint16_t len) {
    if (!data || len == 0U || len > UART4_TX_BUF_SZ || g_u4_tx_busy) return false;
    memcpy(g_u4_tx_dma, data, len);
    g_u4_tx_busy = true;
    if (HAL_UART_Transmit_DMA(&g_huart4, g_u4_tx_dma, len) != HAL_OK) {
        g_u4_tx_busy = false;
        return false;
    }
    return true;
}

bool bsp_uart4_tx_busy(void) { return g_u4_tx_busy; }
uint32_t bsp_uart4_error_count(void) { return g_u4_err_cnt; }

uint32_t bsp_usart1_read(uint8_t *dst, uint32_t max_len) {
    return drain_circular_dma(g_u1_rx_dma, USART1_RX_DMA_SZ,
                              (uint16_t)__HAL_DMA_GET_COUNTER(&g_hdma_u1_rx),
                              &g_u1_rx_rd, dst, max_len);
}

void bsp_usart1_kick_tx(void) {
    if (g_u1_tx_busy) return;
    uint32_t n = owt_ring_read(&g_u1_tx_ring, g_u1_tx_dma, USART1_TX_DMA_SZ);
    if (n == 0U) return;
    g_u1_tx_busy = true;
    if (HAL_UART_Transmit_DMA(&g_huart1, g_u1_tx_dma, (uint16_t)n) != HAL_OK) {
        g_u1_tx_busy = false;
    }
}

uint32_t bsp_usart1_write(const uint8_t *data, uint32_t len) {
    if (!data || len == 0U) return 0U;
    uint32_t w = owt_ring_write(&g_u1_tx_ring, data, len);
    bsp_usart1_kick_tx();
    return w;
}

bool bsp_usart1_set_baud(uint32_t baud) {
    if (baud != 115200U && baud != 460800U && baud != 921600U) return false;
    /* Wait briefly for active DMA TX to drain before switching baud */
    uint32_t guard = 500000U;
    while (g_u1_tx_busy && (guard-- > 0U)) { __NOP(); }
    HAL_UART_AbortReceive(&g_huart1);
    g_huart1.Init.BaudRate = baud;
    if (HAL_UART_Init(&g_huart1) != HAL_OK) return false;
    g_u1_baud = baud;
    g_u1_rx_rd = 0U;
    HAL_UART_Receive_DMA(&g_huart1, g_u1_rx_dma, USART1_RX_DMA_SZ);
    __HAL_UART_ENABLE_IT(&g_huart1, UART_IT_IDLE);
    return true;
}

uint32_t bsp_usart1_get_baud(void)    { return g_u1_baud; }
uint32_t bsp_usart1_dropped_tx(void)  { return g_u1_tx_ring.dropped; }
uint32_t bsp_usart1_error_count(void) { return g_u1_err_cnt; }

/* HAL Callbacks (zero-stall TX continuation + automatic ORE/FE/NE RX recovery!) */
void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart) {
    if (huart == &g_huart4) {
        g_u4_tx_busy = false;
    } else if (huart == &g_huart1) {
        g_u1_tx_busy = false;
        bsp_usart1_kick_tx();
    }
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart) {
    __HAL_UART_CLEAR_OREFLAG(huart);
    __HAL_UART_CLEAR_FEFLAG(huart);
    __HAL_UART_CLEAR_NEFLAG(huart);
    __HAL_UART_CLEAR_PEFLAG(huart);
    if (huart == &g_huart4) {
        g_u4_err_cnt++;
        g_u4_rx_rd = 0U;
        HAL_UART_Receive_DMA(&g_huart4, g_u4_rx_dma, UART4_RX_DMA_SZ);
    } else if (huart == &g_huart1) {
        g_u1_err_cnt++;
        g_u1_rx_rd = 0U;
        HAL_UART_Receive_DMA(&g_huart1, g_u1_rx_dma, USART1_RX_DMA_SZ);
    }
}

void bsp_uart4_irq_handler(void) {
    if (__HAL_UART_GET_FLAG(&g_huart4, UART_FLAG_IDLE)) {
        __HAL_UART_CLEAR_IDLEFLAG(&g_huart4);
    }
    HAL_UART_IRQHandler(&g_huart4);
}

void bsp_usart1_irq_handler(void) {
    if (__HAL_UART_GET_FLAG(&g_huart1, UART_FLAG_IDLE)) {
        __HAL_UART_CLEAR_IDLEFLAG(&g_huart1);
    }
    HAL_UART_IRQHandler(&g_huart1);
}

void bsp_dma1_s2_irq_handler(void) { HAL_DMA_IRQHandler(&g_hdma_u4_rx); }
void bsp_dma1_s4_irq_handler(void) { HAL_DMA_IRQHandler(&g_hdma_u4_tx); }
void bsp_dma2_s5_irq_handler(void) { HAL_DMA_IRQHandler(&g_hdma_u1_rx); }
void bsp_dma2_s7_irq_handler(void) { HAL_DMA_IRQHandler(&g_hdma_u1_tx); }
