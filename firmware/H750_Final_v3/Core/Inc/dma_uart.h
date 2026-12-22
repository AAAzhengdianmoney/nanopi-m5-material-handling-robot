/* ============================================================================
 * dma_uart.h — 通用 DMA 串口收发模块 (USART2 / USART3 复用)
 *
 * 基于 HAL_UARTEx_ReceiveToIdle_DMA (空闲中断 + DMA) 实现不定长报文接收，
 * TX 采用 HAL_UART_Transmit_DMA 非阻塞发送。
 *
 * 用法：
 *   dma_uart_init(&huart2, DMA1_Stream5, DMA1_Stream6,
 *                 DMA_REQUEST_USART2_RX, DMA_REQUEST_USART2_TX, 64);
 *   ...
 *   if (dma_uart_get_line(&huart2, buf, sizeof buf)) { 处理一行 }
 *   dma_uart_send(&huart2, str, len);
 *
 * 接收回调函数 dma_uart_irq() 必须在 HAL_UARTEx_RxEventCallback 中调用。
 * ==========================================================================*/
#ifndef DMA_UART_H
#define DMA_UART_H

#include "stm32h7xx_hal.h"

#ifdef __cplusplus
extern "C" {
#endif

/* DMA buffer 需放在 AXI SRAM, 用下面宏修饰接收缓冲(见链接脚本 .dma_buffers) */
#define DMA_UART_BUF __attribute__((section(".dma_buffers"))) __attribute__((aligned(32)))

/* 初始化的串口数量上限 */
#define DMA_UART_MAX       2

/* 空闲(Idle)检测时允许的悬挂字节数(可视作行尾余量) */
#define DMA_UART_IDLE_LEN  32

typedef struct {
    UART_HandleTypeDef    *huart;
    DMA_HandleTypeDef      hdma_rx;
    DMA_HandleTypeDef      hdma_tx;
    uint16_t               rx_size;    /* 环形缓冲大小 */
    volatile uint16_t      rx_head;    /* DMA 当前写入位置(由硬件更新) */
    uint16_t               rx_tail;    /* 应用已消费位置 */
    uint8_t               *rx_buf;     /* 接收环形缓冲 */
    uint8_t                used;
} dma_uart_t;

/* 初始化一个 DMA 串口。rx_buf 与 tx_buf 由调用方提供(需 4 字节对齐) */
void dma_uart_init(UART_HandleTypeDef *huart,
                   DMA_Stream_TypeDef  *rx_stream, uint32_t rx_request,
                   DMA_Stream_TypeDef  *tx_stream, uint32_t tx_request,
                   uint8_t *rx_buf, uint16_t rx_size);

/* 在 HAL_UARTEx_RxEventCallback 中调用, 更新环形头指针并重启接收 */
void dma_uart_irq(UART_HandleTypeDef *huart);

/* 取出一行(以 \r / \n 结尾), 成功返回长度, 无数据返回 0 */
uint16_t dma_uart_get_line(UART_HandleTypeDef *huart, uint8_t *out, uint16_t maxlen);

/* 非阻塞 DMA 发送; busy 返回 0 表示忙 */
uint8_t dma_uart_send(UART_HandleTypeDef *huart, const uint8_t *data, uint16_t len);

/* 查询是否可读 */
uint8_t dma_uart_available(UART_HandleTypeDef *huart);

#ifdef __cplusplus
}
#endif

#endif /* DMA_UART_H */