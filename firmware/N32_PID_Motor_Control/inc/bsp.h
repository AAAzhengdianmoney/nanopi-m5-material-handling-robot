#ifndef __BSP_H__
#define __BSP_H__

#include "n32g45x.h"
#include <stdio.h>
#include "clock_config.h"

#define DEMO_USART_BAUDRATE ((uint32_t)115200)

/* ============================================================
 *  芯片唯一ID (UID) - 板子身份识别
 * ============================================================
 * N32G452芯片出厂时烧死的96位唯一序列号, 全球唯一, 不可修改
 * 4块板子用同一份固件, 上电读取UID, 查映射表确定板子ID
 *
 * UID存储在3个32位寄存器中:
 *   UID[0]: 0x1FFFF7E8  (低32位)
 *   UID[1]: 0x1FFFF7EC  (中32位)
 *   UID[2]: 0x1FFFF7F0  (高32位)
 *
 * 映射表在 bsp.c 中定义, 上电自动查表
 *
 * 板子ID分配:
 *   ID=1: 左前 LF (主控板)
 *   ID=2: 右前 RF
 *   ID=3: 左后 LR
 *   ID=4: 右后 RR
 *
 * 使用流程:
 *   1. 第一次烧录后, 上电串口会打印UID
 *   2. 记下4块板的UID, 告诉我哪块板装在哪个位置
 *   3. 把UID填入 bsp.c 的 uid_map 映射表
 *   4. 重新编译烧录, 4块板自动识别身份
 * ============================================================ */
#define UID_BASE_ADDR1  0x1FFFF7E8
#define UID_BASE_ADDR2  0x1FFFF7EC
#define UID_BASE_ADDR3  0x1FFFF7F0

void BSP_Init(void);
void USART_Config(void);

/* 读取芯片96位UID (3个32位字)
 * uid0/uid1/uid2: 输出UID的3个字
 */
void BSP_ReadUID(uint32_t *uid0, uint32_t *uid1, uint32_t *uid2);

/* 打印芯片UID (调试用) */
void BSP_PrintUID(void);

/* 读取板级ID (1~4)
 * 通过UID查映射表确定, 未映射返回0 */
uint8_t BSP_ReadBoardID(void);

/* Serial command interface */
uint8_t UART_HasCommand(void);
const char *UART_GetCommand(void);

int fputc(int ch, FILE *f);

#endif /* __BSP_H__ */
