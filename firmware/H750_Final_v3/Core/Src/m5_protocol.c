#include "m5_protocol.h"
#include "dma_uart.h"
#include "pose_controller.h"
#include "chassis_control.h"
#include "motion_tracker.h"
#include "main.h"
#include <string.h>
#include <stdio.h>
#include <stdlib.h>
#include <math.h>

extern void debug_printf(const char *fmt, ...);

#define M5_RX_BUF_SIZE  256     /* DMA 环形接收缓冲(需 AXI SRAM) */
#define POS_PERIOD_MS   100     /* POS 上报周期 (10Hz) */

/* OFFSET 视觉精对位微调参数 */
#define OFFSET_KP          2.0f    /* 微调比例: 速度(mm/s) = KP * 偏移(mm) */
#define OFFSET_VMAX        150.0f  /* 微调最大速度 (mm/s) */
#define OFFSET_DEADBAND    1.0f    /* 偏移死区 (mm), 低于此值不动作 */

static UART_HandleTypeDef *g_m5_uart;
static uint8_t  m5_line_buf[M5_RX_BUF_SIZE];
static uint32_t g_next_pos_ms;

/* M5 接收缓冲放 AXI SRAM(DMA 可访问), USART3 RXDMA=在 it.c 处理空闲中断 */
static uint8_t m5_dma_rx[M5_RX_BUF_SIZE] DMA_UART_BUF;

void m5_protocol_init(UART_HandleTypeDef *huart)
{
    g_m5_uart = huart;
    g_next_pos_ms = HAL_GetTick() + POS_PERIOD_MS;

    /* USART3 = DMA1_Stream1(RX) + DMA1_Stream3(TX), 空闲中断 + DMA 接收 */
    dma_uart_init(huart,
                  DMA1_Stream1, DMA_REQUEST_USART3_RX,
                  DMA1_Stream3, DMA_REQUEST_USART3_TX,
                  m5_dma_rx, M5_RX_BUF_SIZE);
}

static void m5_send(const char *line) {
    HAL_UART_Transmit(g_m5_uart, (uint8_t*)line, strlen(line), 100);
}

static void m5_process_line(const char *line) {
    char hex[96];
    int hl = 0;
    for (int i = 0; line[i] && hl < (int)sizeof(hex) - 4; i++)
        hl += snprintf(hex + hl, sizeof(hex) - hl, "%02X ", (unsigned char)line[i]);
    hex[hl] = '\0';
    debug_printf("[M5] rx hex=[%s] str='%s'\r\n", hex, line);

    while (*line == ' ' || *line == '\t') line++;  /* 跳过前导空白 */

    /* MOVE x,y */
    if (strncmp(line, "MOVE ", 5) == 0 || strncmp(line, "move ", 5) == 0) {
        float x, y;
        if (sscanf(line + 5, "%f,%f", &x, &y) >= 2 || sscanf(line + 5, "%f %f", &x, &y) >= 2) {
            pose_ctrl_goto(x * 0.001f, y * 0.001f, 0.0f);
            debug_printf("[M5] MOVE %.1f,%.1f -> goto(%.3f,%.3f)mm\r\n",
                         x, y, x * 0.001f, y * 0.001f);
            char ack[64];
            snprintf(ack, sizeof(ack), "ACK MOVE %.1f,%.1f\r\n", x, y);
            m5_send(ack);
        }
    }
    /* STOP */
    else if (strncmp(line, "STOP", 4) == 0 || strncmp(line, "stop", 4) == 0) {
        pose_ctrl_cancel();
        m5_send("ACK STOP\r\n");
    }
    /* OFFSET dx,dy,inpos — 视觉精对位微调 (dx,dy 车身系 mm, ~5Hz) */
    else if (strncmp(line, "OFFSET ", 7) == 0 || strncmp(line, "offset ", 7) == 0) {
        float dx, dy; int inpos = 0;
        if (sscanf(line + 7, "%f,%f,%d", &dx, &dy, &inpos) >= 2) {
            if (pose_ctrl_is_moving()) pose_ctrl_cancel();   /* 微调接管 goto */
            if (inpos) {
                chassis_stop();                              /* 到位停 */
            } else {
                float mag = sqrtf(dx*dx + dy*dy);
                if (mag < OFFSET_DEADBAND) {
                    chassis_set_velocity(0.0f, 0.0f, 0.0f);
                } else {
                    float vx = dx * OFFSET_KP;
                    float vy = dy * OFFSET_KP;
                    float v = sqrtf(vx*vx + vy*vy);
                    if (v > OFFSET_VMAX) { float s = OFFSET_VMAX / v; vx *= s; vy *= s; }
                    chassis_set_velocity(vx, vy, 0.0f);
                }
            }
        }
    }
}

void m5_protocol_update(void) {
    /* 从 DMA 环形缓冲取出一行指令(若存在) */
    uint16_t len = dma_uart_get_line(g_m5_uart, m5_line_buf, sizeof(m5_line_buf));
    if (len > 0) {
        m5_process_line((const char*)m5_line_buf);
    }
    uint32_t now = HAL_GetTick();
    if ((int32_t)(now - g_next_pos_ms) >= 0) {
        g_next_pos_ms += POS_PERIOD_MS;
        if ((int32_t)(now - g_next_pos_ms) > 0) g_next_pos_ms = now + POS_PERIOD_MS;

        const motion_data_t *d = motion_tracker_get_data();
        float yaw = d->Y;
        while (yaw >  180.0f) yaw -= 360.0f;
        while (yaw < -180.0f) yaw += 360.0f;
        char buf[64];
        int n = snprintf(buf, sizeof(buf), "POS %.1f,%.1f,%.1f\r\n",
                         d->KX * 1000.0f, d->KY * 1000.0f, yaw);
        if (n > 0 && n < (int)sizeof(buf)) {
            HAL_UART_Transmit(g_m5_uart, (uint8_t*)buf, n, 10);
        }
    }
}

/* DMA 空闲中断 → 空闲接收事件回调.
 * HAL_UART_IRQHandler 检测到 IDLE 后调用本函数, 我们把当前数据交给
 * dma_uart 更新环形头指针并重启 IDLE+DMA 接收等待下一帧。 */
void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size)
{
    (void)Size;
    if (huart->Instance == USART3) {
        dma_uart_irq(huart);
    }
}