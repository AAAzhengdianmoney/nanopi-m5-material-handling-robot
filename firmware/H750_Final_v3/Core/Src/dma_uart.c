/* ============================================================================
 * dma_uart.c — 通用 DMA 串口收发模块
 * ==========================================================================*/
#include "dma_uart.h"
#include <string.h>

/* H7 启用 D-Cache 时, DMA 读写需维护 cache 一致性。
 * rx_buf/tx 位于 AXI SRAM(.data, WBWA) 时, 经 DMA 写回内存的数据
 * CPU 无法经 cache 看到, 需 Invalidate; CPU 写的数据需 Clean 后 DMA 才能读到。 */
static void dma_uart_invalidate(uint8_t *buf, uint16_t len)
{
    SCB_InvalidateDCache_by_Addr((uint32_t *)((uint32_t)buf & ~0x1FU),
                                 (uint32_t)((len + 0x3F) & ~0x1FU));
}
static void dma_uart_clean(uint8_t *buf, uint16_t len)
{
    SCB_CleanDCache_by_Addr((uint32_t *)((uint32_t)buf & ~0x1FU),
                            (uint32_t)((len + 0x3F) & ~0x1FU));
}

static dma_uart_t g_du[DMA_UART_MAX];

static dma_uart_t *dma_uart_find(UART_HandleTypeDef *huart)
{
    for (int i = 0; i < DMA_UART_MAX; i++)
        if (g_du[i].used && g_du[i].huart == huart) return &g_du[i];
    return NULL;
}

void dma_uart_init(UART_HandleTypeDef *huart,
                   DMA_Stream_TypeDef *rx_stream, uint32_t rx_request,
                   DMA_Stream_TypeDef *tx_stream, uint32_t tx_request,
                   uint8_t *rx_buf, uint16_t rx_size)
{
    if (huart == NULL || rx_stream == NULL || rx_buf == NULL) return;

    dma_uart_t *d = NULL;
    for (int i = 0; i < DMA_UART_MAX; i++) { if (!g_du[i].used) { d = &g_du[i]; break; } }
    if (d == NULL) return;

    d->huart    = huart;
    d->rx_size  = rx_size;
    d->rx_head  = 0;
    d->rx_tail  = 0;
    d->rx_buf   = rx_buf;
    d->used     = 1;

    /* 使能 DMA 控制器时钟 (按流地址判断属于 DMA1 还是 DMA2) */
    if ((uintptr_t)rx_stream < (uintptr_t)DMA2_Stream0) __HAL_RCC_DMA1_CLK_ENABLE();
    else                                                __HAL_RCC_DMA2_CLK_ENABLE();
    if ((uintptr_t)tx_stream < (uintptr_t)DMA2_Stream0) __HAL_RCC_DMA1_CLK_ENABLE();
    else                                                __HAL_RCC_DMA2_CLK_ENABLE();

    /* ---- RX DMA ---- */
    d->hdma_rx.Instance                 = rx_stream;
    d->hdma_rx.Init.Request             = rx_request;
    d->hdma_rx.Init.Direction           = DMA_PERIPH_TO_MEMORY;
    d->hdma_rx.Init.PeriphInc           = DMA_PINC_DISABLE;
    d->hdma_rx.Init.MemInc              = DMA_MINC_ENABLE;
    d->hdma_rx.Init.PeriphDataAlignment = DMA_PDATAALIGN_BYTE;
    d->hdma_rx.Init.MemDataAlignment    = DMA_MDATAALIGN_BYTE;
    d->hdma_rx.Init.Mode                = DMA_CIRCULAR;
    d->hdma_rx.Init.Priority            = DMA_PRIORITY_HIGH;
    d->hdma_rx.Init.FIFOMode            = DMA_FIFOMODE_DISABLE;
    if (HAL_DMA_Init(&d->hdma_rx) != HAL_OK) { d->used = 0; return; }

    __HAL_LINKDMA(huart, hdmarx, d->hdma_rx);

    /* ---- TX DMA ---- */
    d->hdma_tx.Instance                 = tx_stream;
    d->hdma_tx.Init.Request             = tx_request;
    d->hdma_tx.Init.Direction           = DMA_MEMORY_TO_PERIPH;
    d->hdma_tx.Init.PeriphInc           = DMA_PINC_DISABLE;
    d->hdma_tx.Init.MemInc              = DMA_MINC_ENABLE;
    d->hdma_tx.Init.PeriphDataAlignment = DMA_PDATAALIGN_BYTE;
    d->hdma_tx.Init.MemDataAlignment    = DMA_MDATAALIGN_BYTE;
    d->hdma_tx.Init.Mode                = DMA_NORMAL;
    d->hdma_tx.Init.Priority            = DMA_PRIORITY_MEDIUM;
    d->hdma_tx.Init.FIFOMode            = DMA_FIFOMODE_DISABLE;
    if (HAL_DMA_Init(&d->hdma_tx) != HAL_OK) { d->used = 0; return; }

    __HAL_LINKDMA(huart, hdmatx, d->hdma_tx);

    /* ---- 使能 UART 全局中断(空闲中断需在 UART 层处理) ---- */
    HAL_NVIC_SetPriority(huart->Instance == USART2 ? USART2_IRQn
                         : USART3_IRQn, 5, 0);
    HAL_NVIC_EnableIRQ(huart->Instance == USART2 ? USART2_IRQn
                       : USART3_IRQn);

    /* ---- 启动 IDLE + DMA 接收 ---- */
    HAL_UARTEx_ReceiveToIdle_DMA(huart, rx_buf, rx_size);
    __HAL_UART_ENABLE_IT(huart, UART_IT_IDLE);
}

void dma_uart_irq(UART_HandleTypeDef *huart)
{
    dma_uart_t *d = dma_uart_find(huart);
    if (d == NULL) return;
    d->rx_head = (uint16_t)(d->rx_size - __HAL_DMA_GET_COUNTER(&d->hdma_rx));
    /* DMA 已把新数据写回 AXI SRAM, CPU 读取前需使缓存失效 */
    dma_uart_invalidate(d->rx_buf, d->rx_size);
    /* 重新启动接收(进入空闲等待下一帧) */
    HAL_UARTEx_ReceiveToIdle_DMA(huart, d->rx_buf, d->rx_size);
    __HAL_UART_ENABLE_IT(huart, UART_IT_IDLE);
}

uint16_t dma_uart_get_line(UART_HandleTypeDef *huart, uint8_t *out, uint16_t maxlen)
{
    dma_uart_t *d = dma_uart_find(huart);
    if (d == NULL || out == NULL) return 0;

    uint16_t head = d->rx_head;
    if (head == d->rx_tail) return 0;

    /* 只在缓冲里存在完整行(含换行)时才消费, 半行保留等下一帧补全 */
    {
        uint16_t i = d->rx_tail;
        int has_eol = 0;
        while (i != head) {
            if (d->rx_buf[i] == '\r' || d->rx_buf[i] == '\n') { has_eol = 1; break; }
            i = (i + 1) % d->rx_size;
        }
        if (!has_eol) return 0;
    }

    uint16_t len = 0;
    while (d->rx_tail != head && len < maxlen - 1)
    {
        uint8_t c = d->rx_buf[d->rx_tail];
        d->rx_tail = (d->rx_tail + 1) % d->rx_size;
        if (c == '\r' || c == '\n')
        {
            out[len] = '\0';
            return len;                 /* 返回一行(不含换行) */
        }
        out[len++] = c;
    }
    out[len] = '\0';
    return len;
}

uint16_t dma_uart_available_bytes(UART_HandleTypeDef *huart)
{
    dma_uart_t *d = dma_uart_find(huart);
    if (d == NULL) return 0;
    return (uint16_t)((d->rx_size + d->rx_head - d->rx_tail) % d->rx_size);
}

uint8_t dma_uart_send(UART_HandleTypeDef *huart, const uint8_t *data, uint16_t len)
{
    if (huart == NULL || len == 0) return 1;
    if (huart->gState != HAL_UART_STATE_READY) return 0;
    /* CPU 写入的数据需 Clean 回内存, DMA 才能读到最新内容 */
    dma_uart_clean((uint8_t *)data, len);
    return HAL_UART_Transmit_DMA(huart, (uint8_t *)data, len) == HAL_OK;
}

uint8_t dma_uart_available(UART_HandleTypeDef *huart)
{
    return dma_uart_available_bytes(huart) > 0;
}