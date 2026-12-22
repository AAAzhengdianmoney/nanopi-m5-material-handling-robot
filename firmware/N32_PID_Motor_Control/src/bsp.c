#include "bsp.h"
#include <string.h>

/* ============================================================
 *  UID映射表
 * ============================================================
 * 把4块板子的芯片UID填进去, 对应轮子ID (1~4)
 *
 *   ID=1: 左前 LF (主控板)
 *   ID=2: 右前 RF
 *   ID=3: 左后 LR
 *   ID=4: 右后 RR
 *
 * ★★★ 使用方法 ★★★
 *   1. 第一次烧录后上电, 串口会打印: "Chip UID: xx-xx-xx-xx-xx-xx-xx-xx-xx"
 *   2. 记下4块板的UID
 *   3. 把UID填到下面的表里 (3个32位十六进制数)
 *   4. 重新编译烧录
 *
 * 临时映射: 如果UID没匹配上, 默认返回1 (主控板)
 * 这样第一次烧录时所有板子都能打印UID
 * ============================================================ */
typedef struct
{
    uint32_t uid0;
    uint32_t uid1;
    uint32_t uid2;
    uint8_t  board_id;
} UID_Map_t;

/* ★★★ 在这里填入4块板子的UID ★★★ */
static const UID_Map_t uid_map[] = {
    /* uid0,          uid1,          uid2,          board_id */
    { 0x00000000,     0x00000000,     0x00000000,     1 },  /* 左前 LF - 主控板 (填入实际UID) */
    { 0x00000000,     0x00000000,     0x00000000,     2 },  /* 右前 RF */
    { 0x00000000,     0x00000000,     0x00000000,     3 },  /* 左后 LR */
    { 0x00000000,     0x00000000,     0x00000000,     4 },  /* 右后 RR */
};
#define UID_MAP_SIZE  (sizeof(uid_map) / sizeof(uid_map[0]))

/* ========== 读取芯片96位UID ========== */
void BSP_ReadUID(uint32_t *uid0, uint32_t *uid1, uint32_t *uid2)
{
    *uid0 = *(uint32_t *)UID_BASE_ADDR1;
    *uid1 = *(uint32_t *)UID_BASE_ADDR2;
    *uid2 = *(uint32_t *)UID_BASE_ADDR3;
}

/* ========== 打印芯片UID (调试用) ==========
 * 输出格式:
 *   UID Word 0: 0xXXXXXXXX
 *   UID Word 1: 0xXXXXXXXX
 *   UID Word 2: 0xXXXXXXXX
 *   UID Bytes:  XX-XX-XX-XX-XX-XX-XX-XX-XX-XX-XX-XX
 * (3个32位字 = 12字节 = 96位唯一序列号)
 */
void BSP_PrintUID(void)
{
    uint32_t uid0, uid1, uid2;
    uint8_t *p;

    BSP_ReadUID(&uid0, &uid1, &uid2);

    printf("UID Word 0: 0x%08lX\r\n", (unsigned long)uid0);
    printf("UID Word 1: 0x%08lX\r\n", (unsigned long)uid1);
    printf("UID Word 2: 0x%08lX\r\n", (unsigned long)uid2);

    p = (uint8_t *)&uid0;
    printf("UID Bytes:  %02X-%02X-%02X-%02X-", p[0], p[1], p[2], p[3]);
    p = (uint8_t *)&uid1;
    printf("%02X-%02X-%02X-%02X-", p[0], p[1], p[2], p[3]);
    p = (uint8_t *)&uid2;
    printf("%02X-%02X-%02X-%02X\r\n", p[0], p[1], p[2], p[3]);
}

/* ========== 读取板级ID (1~4) ==========
 * 通过UID查映射表确定板子身份
 * 返回: 1~4 对应轮子ID, 0=未映射
 */
uint8_t BSP_ReadBoardID(void)
{
    uint32_t uid0, uid1, uid2;
    uint8_t i;

    BSP_ReadUID(&uid0, &uid1, &uid2);

    /* 查映射表 */
    for (i = 0; i < UID_MAP_SIZE; i++)
    {
        if (uid_map[i].uid0 == uid0 &&
            uid_map[i].uid1 == uid1 &&
            uid_map[i].uid2 == uid2)
        {
            return uid_map[i].board_id;
        }
    }

    /* UID未匹配, 返回0
     * 第一次烧录时所有板子都会走到这里, 方便读UID */
    return 0;
}

/* ========== BSP总初始化 ========== */
void BSP_Init(void)
{
    NVIC_PriorityGroupConfig(NVIC_PriorityGroup_2);
    Clock_Init();
    USART_Config();

    /* 不再需要BoardID_GPIO_Init()
     * UID从芯片内部寄存器读取, 不需要GPIO引脚 */
}

/* ========== 串口配置 ========== */
void USART_Config(void)
{
    GPIO_InitType GPIO_InitStructure;
    USART_InitType USART_InitStructure;

    RCC_EnableAPB2PeriphClk(RCC_APB2_PERIPH_USART1 | RCC_APB2_PERIPH_GPIOA | RCC_APB2_PERIPH_AFIO, ENABLE);

    GPIO_InitStruct(&GPIO_InitStructure);
    GPIO_InitStructure.Pin        = GPIO_PIN_9;
    GPIO_InitStructure.GPIO_Mode  = GPIO_Mode_AF_PP;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_InitPeripheral(GPIOA, &GPIO_InitStructure);

    GPIO_InitStructure.Pin       = GPIO_PIN_10;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IN_FLOATING;
    GPIO_InitPeripheral(GPIOA, &GPIO_InitStructure);

    USART_InitStructure.BaudRate            = DEMO_USART_BAUDRATE;
    USART_InitStructure.WordLength           = USART_WL_8B;
    USART_InitStructure.StopBits             = USART_STPB_1;
    USART_InitStructure.Parity               = USART_PE_NO;
    USART_InitStructure.Mode                 = USART_MODE_TX | USART_MODE_RX;
    USART_InitStructure.HardwareFlowControl   = USART_HFCTRL_NONE;
    USART_Init(USART1, &USART_InitStructure);

    /* Enable RX interrupt for serial command input
     * USART1 priority: preemption=3 (lowest), sub=0
     * Must not preempt TIM4(step)/TIM2(PID)/CAN(RX) */
    {
        NVIC_InitType NVIC_InitStructure;
        USART_ConfigInt(USART1, USART_INT_RXDNE, ENABLE);
        NVIC_InitStructure.NVIC_IRQChannel                   = USART1_IRQn;
        NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority  = 3;
        NVIC_InitStructure.NVIC_IRQChannelSubPriority         = 0;
        NVIC_InitStructure.NVIC_IRQChannelCmd                 = ENABLE;
        NVIC_Init(&NVIC_InitStructure);
    }

    USART_Enable(USART1, ENABLE);
}

/* ========== USART1 RX buffer ========== */
#define UART_RX_BUF_SIZE  32
static char uart_rx_buf[UART_RX_BUF_SIZE];
static uint8_t uart_rx_idx = 0;
static volatile uint8_t uart_cmd_ready = 0;
static char uart_cmd_str[UART_RX_BUF_SIZE];

/* ========== USART1 ISR - serial command input ========== */
void USART1_IRQHandler(void)
{
    if (USART_GetIntStatus(USART1, USART_INT_RXDNE) != RESET)
    {
        char ch = (char)USART_ReceiveData(USART1);

        if (ch == '\r' || ch == '\n')
        {
            if (uart_rx_idx > 0)
            {
                uart_rx_buf[uart_rx_idx] = '\0';
                memcpy(uart_cmd_str, uart_rx_buf, uart_rx_idx + 1);
                uart_cmd_ready = 1;
                uart_rx_idx = 0;
            }
        }
        else if (uart_rx_idx < UART_RX_BUF_SIZE - 1)
        {
            uart_rx_buf[uart_rx_idx++] = ch;
        }
    }
}

/* ========== Check if a serial command is available ========== */
uint8_t UART_HasCommand(void)
{
    return uart_cmd_ready;
}

/* ========== Get the serial command string ========== */
const char *UART_GetCommand(void)
{
    uart_cmd_ready = 0;
    return uart_cmd_str;
}

/* ========== printf重定向 ========== */
int fputc(int ch, FILE *f)
{
    USART_SendData(USART1, (uint8_t)ch);
    while (USART_GetFlagStatus(USART1, USART_FLAG_TXDE) == RESET)
        ;
    return ch;
}
