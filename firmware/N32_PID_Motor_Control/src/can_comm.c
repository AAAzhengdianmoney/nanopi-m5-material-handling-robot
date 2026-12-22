#include "can_comm.h"
#include "clock_config.h"
#include "bsp.h"

/* ========== 运行时CAN节点ID ==========
 * 在 main.c 中通过 BSP_ReadBoardID() (芯片UID查表) 赋值
 * 范围: 1~4, 0=未映射
 */
uint8_t can_node_id = 0;

/* 主控板汇总的4路电机状态 [0]=LF [1]=RF [2]=LR [3]=RR */
MotorStatus_TypeDef motor_status_all[4];

/* ========== 内部辅助: 等待发送完成 ========== */
static uint8_t CAN_WaitTxComplete(uint8_t mailbox)
{
    uint16_t timeout = 0xFFFF;
    while ((CAN_TransmitSTS(CAN1, mailbox) != CAN_TxSTS_Ok) && (timeout != 0))
        timeout--;
    return (timeout != 0) ? 1 : 0;
}

void CAN_Comm_Init(void)
{
    GPIO_InitType GPIO_InitStructure;
    CAN_InitType CAN_InitStructure;
    CAN_FilterInitType CAN_FilterInitStructure;
    NVIC_InitType NVIC_InitStructure;
    uint32_t apb1_freq;
    uint16_t cmd_id;

    /* can_node_id 已在 main.c 中通过UID查表赋值 (1~4) */
    /* 本板的命令ID */
    cmd_id = CAN_ID_CMD_BASE + can_node_id;

    RCC_EnableAPB1PeriphClk(RCC_APB1_PERIPH_CAN1, ENABLE);
    RCC_EnableAPB2PeriphClk(RCC_APB2_PERIPH_GPIOA | RCC_APB2_PERIPH_AFIO, ENABLE);

    /* CAN RX (PA11) - 上拉输入 */
    GPIO_InitStruct(&GPIO_InitStructure);
    GPIO_InitStructure.Pin       = GPIO_PIN_11;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IPU;
    GPIO_InitPeripheral(GPIOA, &GPIO_InitStructure);

    /* CAN TX (PA12) - 复用推挽 */
    GPIO_InitStructure.Pin        = GPIO_PIN_12;
    GPIO_InitStructure.GPIO_Mode  = GPIO_Mode_AF_PP;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_InitPeripheral(GPIOA, &GPIO_InitStructure);

    CAN_DeInit(CAN1);
    CAN_InitStruct(&CAN_InitStructure);
    CAN_InitStructure.TTCM          = DISABLE;
    CAN_InitStructure.ABOM          = ENABLE;   /* 自动离线恢复 */
    CAN_InitStructure.AWKUM         = DISABLE;
    CAN_InitStructure.NART          = DISABLE;
    CAN_InitStructure.RFLM          = DISABLE;
    CAN_InitStructure.TXFP          = ENABLE;
    CAN_InitStructure.OperatingMode = CAN_Normal_Mode;
    CAN_InitStructure.RSJW          = CAN_RSJW_1tq;

    /* 动态波特率配置: 目标1Mbps */
    apb1_freq = Clock_GetAPB1Freq();

    if (apb1_freq >= 36000000)
    {
        /* APB1=36MHz: 1+5+3=9tq, presc=4 -> 36/(4*9)=1Mbps */
        CAN_InitStructure.TBS1             = CAN_TBS1_5tq;
        CAN_InitStructure.TBS2             = CAN_TBS2_3tq;
        CAN_InitStructure.BaudRatePrescaler = 4;
    }
    else if (apb1_freq >= 32000000)
    {
        /* APB1=32MHz: 1+13+2=16tq, presc=2 -> 32/(2*16)=1Mbps */
        CAN_InitStructure.TBS1             = CAN_TBS1_13tq;
        CAN_InitStructure.TBS2             = CAN_TBS2_2tq;
        CAN_InitStructure.BaudRatePrescaler = 2;
    }
    else
    {
        /* APB1=8MHz (HSI fallback): 1+5+2=8tq, presc=1 -> 8/(1*8)=1Mbps */
        CAN_InitStructure.TBS1             = CAN_TBS1_5tq;
        CAN_InitStructure.TBS2             = CAN_TBS2_2tq;
        CAN_InitStructure.BaudRatePrescaler = 1;
    }

    CAN_Init(CAN1, &CAN_InitStructure);

    /* ============================================================
     * 滤波器配置 (4个过滤器, 列表模式, 共8个ID)
     * ============================================================
     * Filter 0 (FIFO0):
     *   - 广播命令 (0x200)
     *   - 本板命令 (0x200 + ID)
     * Filter 1 (FIFO0):
     *   - 底盘运动控制命令 (0x300)
     *   - 4轮同步速度广播 (0x310)
     * Filter 2 (FIFO0):
     *   - 本板PID参数命令 (0x400 + ID)
     *   - (保留)
     * Filter 3 (FIFO0):
     *   - 故障广播 (0x600) - 任一板故障, 所有板同步停机
     *   - 全局控制命令 (0x700) - 统一使能/失能/复位
     * ============================================================ */

    /* 过滤器0: 广播 + 本板命令 */
    CAN_FilterInitStructure.Filter_Num            = 0;
    CAN_FilterInitStructure.Filter_Mode           = CAN_Filter_IdListMode;
    CAN_FilterInitStructure.Filter_Scale          = CAN_Filter_32bitScale;
    CAN_FilterInitStructure.Filter_HighId         = (CAN_ID_CMD_BROADCAST << 5) & 0xFFE0;
    CAN_FilterInitStructure.Filter_LowId          = (cmd_id << 5) & 0xFFE0;
    CAN_FilterInitStructure.FilterMask_HighId     = 0;
    CAN_FilterInitStructure.FilterMask_LowId      = 0;
    CAN_FilterInitStructure.Filter_FIFOAssignment = CAN_FIFO0;
    CAN_FilterInitStructure.Filter_Act            = ENABLE;
    CAN1_InitFilter(&CAN_FilterInitStructure);

    /* 过滤器1: 底盘命令 + 同步速度广播 */
    CAN_FilterInitStructure.Filter_Num            = 1;
    CAN_FilterInitStructure.Filter_Mode           = CAN_Filter_IdListMode;
    CAN_FilterInitStructure.Filter_Scale          = CAN_Filter_32bitScale;
    CAN_FilterInitStructure.Filter_HighId         = (CAN_ID_CHASSIS_CMD << 5) & 0xFFE0;
    CAN_FilterInitStructure.Filter_LowId          = (CAN_ID_SYNC_SPEED << 5) & 0xFFE0;
    CAN_FilterInitStructure.FilterMask_HighId     = 0;
    CAN_FilterInitStructure.FilterMask_LowId      = 0;
    CAN_FilterInitStructure.Filter_FIFOAssignment = CAN_FIFO0;
    CAN_FilterInitStructure.Filter_Act            = ENABLE;
    CAN1_InitFilter(&CAN_FilterInitStructure);

    /* 过滤器2: 本板PID命令 */
    {
        uint16_t pid_cmd_id = CAN_ID_PID_BASE + can_node_id;
        CAN_FilterInitStructure.Filter_Num            = 2;
        CAN_FilterInitStructure.Filter_Mode           = CAN_Filter_IdListMode;
        CAN_FilterInitStructure.Filter_Scale          = CAN_Filter_32bitScale;
        CAN_FilterInitStructure.Filter_HighId         = (pid_cmd_id << 5) & 0xFFE0;
        CAN_FilterInitStructure.Filter_LowId          = 0;  /* 第二个ID位留空 */
        CAN_FilterInitStructure.FilterMask_HighId     = 0;
        CAN_FilterInitStructure.FilterMask_LowId      = 0;
        CAN_FilterInitStructure.Filter_FIFOAssignment = CAN_FIFO0;
        CAN_FilterInitStructure.Filter_Act            = ENABLE;
        CAN1_InitFilter(&CAN_FilterInitStructure);
    }

    /* 过滤器3: 故障广播 + 全局控制命令 */
    CAN_FilterInitStructure.Filter_Num            = 3;
    CAN_FilterInitStructure.Filter_Mode           = CAN_Filter_IdListMode;
    CAN_FilterInitStructure.Filter_Scale          = CAN_Filter_32bitScale;
    CAN_FilterInitStructure.Filter_HighId         = (CAN_ID_FAULT_BROADCAST << 5) & 0xFFE0;
    CAN_FilterInitStructure.Filter_LowId          = (CAN_ID_GLOBAL_CTRL << 5) & 0xFFE0;
    CAN_FilterInitStructure.FilterMask_HighId     = 0;
    CAN_FilterInitStructure.FilterMask_LowId      = 0;
    CAN_FilterInitStructure.Filter_FIFOAssignment = CAN_FIFO0;
    CAN_FilterInitStructure.Filter_Act            = ENABLE;
    CAN1_InitFilter(&CAN_FilterInitStructure);

    /* ============================================================
     * 过滤器4: 主控板接收所有电机状态帧 (0x100~0x107)
     * ============================================================
     * 主控板(1号板)需要接收2~4号板的状态上报 (0x102~0x104)
     * 用掩码模式, ID=0x100, mask=0x1F8, 匹配0x100~0x107
     * 从控板不需要此过滤器
     * ============================================================ */
    if (can_node_id == 1)  /* BOARD_ID_MASTER */
    {
        CAN_FilterInitStructure.Filter_Num            = 4;
        CAN_FilterInitStructure.Filter_Mode           = CAN_Filter_IdMaskMode;
        CAN_FilterInitStructure.Filter_Scale          = CAN_Filter_32bitScale;
        CAN_FilterInitStructure.Filter_HighId         = (0x100 << 5) & 0xFFE0;  /* 滤波ID */
        CAN_FilterInitStructure.FilterMask_HighId     = (0x1F8 << 5) & 0xFFE0;  /* 掩码 */
        CAN_FilterInitStructure.Filter_LowId          = 0;
        CAN_FilterInitStructure.FilterMask_LowId      = 0;
        CAN_FilterInitStructure.Filter_FIFOAssignment = CAN_FIFO0;
        CAN_FilterInitStructure.Filter_Act            = ENABLE;
        CAN1_InitFilter(&CAN_FilterInitStructure);
    }

    /* 启用FIFO0接收中断 */
    CAN_INTConfig(CAN1, CAN_INT_FMP0, ENABLE);

    NVIC_InitStructure.NVIC_IRQChannel                   = USB_LP_CAN1_RX0_IRQn;
    NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority  = 2;
    NVIC_InitStructure.NVIC_IRQChannelSubPriority         = 1;
    NVIC_InitStructure.NVIC_IRQChannelCmd                 = ENABLE;
    NVIC_Init(&NVIC_InitStructure);
}

/* ========== 发送本板电机状态数据 (ID=0x10x) ==========
 * 各板每100ms发送, H750接收4路电机运动信息
 *
 * actual_rpm:  实际转速 (编码器测量值)
 * target_rpm:  目标转速 (斜坡后的目标值)
 * angle:       编码器角度 (0-16383)
 * status:      电机状态码
 * prot_flags:  保护标志位
 */
void CAN_SendMotorData(int16_t actual_rpm, int16_t target_rpm,
                       uint16_t angle, uint8_t status, uint8_t prot_flags)
{
    CanTxMessage TxMessage;
    uint8_t mailbox;
    uint16_t data_id = CAN_ID_DATA_BASE + can_node_id;

    TxMessage.StdId = data_id;
    TxMessage.IDE   = CAN_ID_STD;
    TxMessage.RTR   = CAN_RTRQ_Data;
    TxMessage.DLC   = 8;

    /* Byte 0..1: actual_rpm */
    TxMessage.Data[0] = (uint8_t)(actual_rpm & 0xFF);
    TxMessage.Data[1] = (uint8_t)((actual_rpm >> 8) & 0xFF);
    /* Byte 2..3: target_rpm */
    TxMessage.Data[2] = (uint8_t)(target_rpm & 0xFF);
    TxMessage.Data[3] = (uint8_t)((target_rpm >> 8) & 0xFF);
    /* Byte 4..5: angle */
    TxMessage.Data[4] = (uint8_t)(angle & 0xFF);
    TxMessage.Data[5] = (uint8_t)((angle >> 8) & 0xFF);
    /* Byte 6: status */
    TxMessage.Data[6] = status;
    /* Byte 7: prot_flags */
    TxMessage.Data[7] = prot_flags;

    mailbox = CAN_TransmitMessage(CAN1, &TxMessage);
    CAN_WaitTxComplete(mailbox);
}

/* ========== 发送4轮同步速度广播 ==========
 * ID=0x310, DLC=8
 * 主控板(1号板)每10ms调用一次, 同步下发4轮目标速度
 * 所有板子收到后直接使用, 跳过本地运动学和斜坡
 *
 * rpm_lf/rf/lr/rr: 4个轮子的目标RPM (int16, 小端)
 */
void CAN_SendSyncSpeed(int16_t rpm_lf, int16_t rpm_rf,
                       int16_t rpm_lr, int16_t rpm_rr)
{
    CanTxMessage TxMessage;
    uint8_t mailbox;

    TxMessage.StdId = CAN_ID_SYNC_SPEED;
    TxMessage.IDE   = CAN_ID_STD;
    TxMessage.RTR   = CAN_RTRQ_Data;
    TxMessage.DLC   = 8;

    /* Byte 0~1: LF (左前) */
    TxMessage.Data[0] = (uint8_t)(rpm_lf & 0xFF);
    TxMessage.Data[1] = (uint8_t)((rpm_lf >> 8) & 0xFF);
    /* Byte 2~3: RF (右前) */
    TxMessage.Data[2] = (uint8_t)(rpm_rf & 0xFF);
    TxMessage.Data[3] = (uint8_t)((rpm_rf >> 8) & 0xFF);
    /* Byte 4~5: LR (左后) */
    TxMessage.Data[4] = (uint8_t)(rpm_lr & 0xFF);
    TxMessage.Data[5] = (uint8_t)((rpm_lr >> 8) & 0xFF);
    /* Byte 6~7: RR (右后) */
    TxMessage.Data[6] = (uint8_t)(rpm_rr & 0xFF);
    TxMessage.Data[7] = (uint8_t)((rpm_rr >> 8) & 0xFF);

    mailbox = CAN_TransmitMessage(CAN1, &TxMessage);
    CAN_WaitTxComplete(mailbox);
}

/* ========== 发送故障广播 ==========
 * ID=0x600, DLC=2
 * 任一板检测到故障时调用, 通知CAN总线上所有板子同步停机
 *
 * source_id:   故障源节点ID (1~4)
 * fault_flags: 故障标志位 (同prot_flags定义)
 */
void CAN_SendFaultBroadcast(uint8_t source_id, uint8_t fault_flags)
{
    CanTxMessage TxMessage;
    uint8_t mailbox;

    TxMessage.StdId = CAN_ID_FAULT_BROADCAST;
    TxMessage.IDE   = CAN_ID_STD;
    TxMessage.RTR   = CAN_RTRQ_Data;
    TxMessage.DLC   = 2;

    TxMessage.Data[0] = source_id;
    TxMessage.Data[1] = fault_flags;

    mailbox = CAN_TransmitMessage(CAN1, &TxMessage);
    CAN_WaitTxComplete(mailbox);
}

/* ========== 发送全局控制命令 ==========
 * ID=0x700, DLC=1
 * ctrl_cmd: GLOBAL_CMD_ENABLE / DISABLE / FAULT_RESET
 */
void CAN_SendGlobalCtrl(uint8_t ctrl_cmd)
{
    CanTxMessage TxMessage;
    uint8_t mailbox;

    TxMessage.StdId = CAN_ID_GLOBAL_CTRL;
    TxMessage.IDE   = CAN_ID_STD;
    TxMessage.RTR   = CAN_RTRQ_Data;
    TxMessage.DLC   = 1;

    TxMessage.Data[0] = ctrl_cmd;

    mailbox = CAN_TransmitMessage(CAN1, &TxMessage);
    CAN_WaitTxComplete(mailbox);
}

/* ========== 发送单板速度命令 ========== */
void CAN_SendMotorCmd(uint8_t motor_id, int16_t target_rpm,
                      uint8_t mode, uint8_t clear_prot, int32_t target_pos)
{
    CanTxMessage TxMessage;
    uint8_t mailbox;

    if (motor_id < 1 || motor_id > 4)
        return;

    TxMessage.StdId = CAN_ID_CMD_BASE + motor_id;
    TxMessage.IDE   = CAN_ID_STD;
    TxMessage.RTR   = CAN_RTRQ_Data;
    TxMessage.DLC   = 8;

    TxMessage.Data[0] = (uint8_t)(target_rpm & 0xFF);
    TxMessage.Data[1] = (uint8_t)((target_rpm >> 8) & 0xFF);
    TxMessage.Data[2] = mode;
    TxMessage.Data[3] = clear_prot ? 0x01 : 0x00;
    TxMessage.Data[4] = (uint8_t)(target_pos & 0xFF);
    TxMessage.Data[5] = (uint8_t)((target_pos >> 8) & 0xFF);
    TxMessage.Data[6] = (uint8_t)((target_pos >> 16) & 0xFF);
    TxMessage.Data[7] = (uint8_t)((target_pos >> 24) & 0xFF);

    mailbox = CAN_TransmitMessage(CAN1, &TxMessage);
    CAN_WaitTxComplete(mailbox);
}

/* ========== 发送广播速度命令 ========== */
void CAN_SendBroadcastCmd(int16_t target_rpm, uint8_t mode,
                          uint8_t clear_prot, int32_t target_pos)
{
    CanTxMessage TxMessage;
    uint8_t mailbox;

    TxMessage.StdId = CAN_ID_CMD_BROADCAST;
    TxMessage.IDE   = CAN_ID_STD;
    TxMessage.RTR   = CAN_RTRQ_Data;
    TxMessage.DLC   = 8;

    TxMessage.Data[0] = (uint8_t)(target_rpm & 0xFF);
    TxMessage.Data[1] = (uint8_t)((target_rpm >> 8) & 0xFF);
    TxMessage.Data[2] = mode;
    TxMessage.Data[3] = clear_prot ? 0x01 : 0x00;
    TxMessage.Data[4] = (uint8_t)(target_pos & 0xFF);
    TxMessage.Data[5] = (uint8_t)((target_pos >> 8) & 0xFF);
    TxMessage.Data[6] = (uint8_t)((target_pos >> 16) & 0xFF);
    TxMessage.Data[7] = (uint8_t)((target_pos >> 24) & 0xFF);

    mailbox = CAN_TransmitMessage(CAN1, &TxMessage);
    CAN_WaitTxComplete(mailbox);
}

/* ========== 发送麦克纳姆轮底盘运动命令 ==========
 * ID=0x300
 *   vx_mm_s:       前后速度 (mm/s), 正=前进
 *   vy_mm_s:       左右速度 (mm/s), 正=向左
 *   omega_mrad_s:  角速度 (mrad/s), 正=逆时针
 *   flags:         命令标志位
 */
void CAN_SendChassisCmd(int16_t vx_mm_s, int16_t vy_mm_s,
                        int16_t omega_mrad_s, uint8_t flags)
{
    CanTxMessage TxMessage;
    uint8_t mailbox;

    TxMessage.StdId = CAN_ID_CHASSIS_CMD;
    TxMessage.IDE   = CAN_ID_STD;
    TxMessage.RTR   = CAN_RTRQ_Data;
    TxMessage.DLC   = 8;

    /* Byte 0~1: vx (int16 little-endian, mm/s) */
    TxMessage.Data[0] = (uint8_t)(vx_mm_s & 0xFF);
    TxMessage.Data[1] = (uint8_t)((vx_mm_s >> 8) & 0xFF);

    /* Byte 2~3: vy (int16 little-endian, mm/s) */
    TxMessage.Data[2] = (uint8_t)(vy_mm_s & 0xFF);
    TxMessage.Data[3] = (uint8_t)((vy_mm_s >> 8) & 0xFF);

    /* Byte 4~5: omega (int16 little-endian, mrad/s) */
    TxMessage.Data[4] = (uint8_t)(omega_mrad_s & 0xFF);
    TxMessage.Data[5] = (uint8_t)((omega_mrad_s >> 8) & 0xFF);

    /* Byte 6: flags */
    TxMessage.Data[6] = flags;

    /* Byte 7: 保留 */
    TxMessage.Data[7] = 0;

    mailbox = CAN_TransmitMessage(CAN1, &TxMessage);
    CAN_WaitTxComplete(mailbox);
}

/* ========== 发送PID参数上报 ========== */
void CAN_SendPIDData(uint8_t pid_select, int16_t kp_x1000, int16_t ki_x1000,
                     int16_t kd_x1000, int16_t integral_limit_x1000)
{
    CanTxMessage TxMessage;
    uint8_t mailbox;
    uint16_t data_id = CAN_ID_PID_DATA_BASE + can_node_id;

    (void)integral_limit_x1000;

    TxMessage.StdId = data_id;
    TxMessage.IDE   = CAN_ID_STD;
    TxMessage.RTR   = CAN_RTRQ_Data;
    TxMessage.DLC   = 8;

    TxMessage.Data[0] = pid_select;
    TxMessage.Data[1] = 0;
    TxMessage.Data[2] = (uint8_t)(kp_x1000 & 0xFF);
    TxMessage.Data[3] = (uint8_t)((kp_x1000 >> 8) & 0xFF);
    TxMessage.Data[4] = (uint8_t)(ki_x1000 & 0xFF);
    TxMessage.Data[5] = (uint8_t)((ki_x1000 >> 8) & 0xFF);
    TxMessage.Data[6] = (uint8_t)(kd_x1000 & 0xFF);
    TxMessage.Data[7] = (uint8_t)((kd_x1000 >> 8) & 0xFF);

    mailbox = CAN_TransmitMessage(CAN1, &TxMessage);
    CAN_WaitTxComplete(mailbox);
}
