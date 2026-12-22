#include "main.h"
#include <stdlib.h>

/* ============================================================
 *  N32G452 + TMC2209-LA + AS5047P 麦克纳姆轮电机控制
 * ============================================================
 *
 * 系统架构:
 *   CAN底盘命令(vx,vy,ω) -> 运动学逆解 -> 速度斜坡 -> 速度PID -> 电机
 *                                                              ^
 *                                                              |
 *                                                       AS5047P编码器
 *
 * 分布式架构:
 *   4块板子挂在CAN总线上, 每块板子:
 *     - 通过GPIO引脚读取自己的ID (1~4 = LF, RF, LR, RR)
 *     - 收到底盘命令后, 本地计算本电机的目标速度
 *     - 本地执行PID闭环控制
 *     - 周期性上报状态
 *
 * 同步机制:
 *   - 所有板子同时收到CAN广播命令 (CAN总线传播延迟<100us)
 *   - 速度斜坡保证平滑加减速, 微小时间差不影响
 *   - 4块板子相同固件, 相同参数, 运动学计算结果一致
 *
 * 保护:
 *   - 堵转保护
 *   - 超速保护
 *   - TMC2209 DIAG错误保护 (过温/短路/开路)
 *   - 编码器通信故障保护
 * ============================================================ */

/* ========== 全局变量 ========== */
PID_TypeDef speed_pid;
PID_TypeDef pos_pid;

SpeedRamp_TypeDef speed_ramp;  /* 速度斜坡 (本板PID用) */

/* ========== 全局同步斜坡 (仅主控板使用) ==========
 * 主控板(1号板)统一计算4轮斜坡, 然后通过CAN广播
 * 这样4轮速度变化完全同步, 不会出现各板独立斜坡导致的不同步
 */
SpeedRamp_TypeDef global_ramp[4];  /* 4轮全局斜坡 [LF, RF, LR, RR] */
static uint8_t is_master_board = 0;       /* 是否为主控板 */
volatile uint16_t h750_heartbeat_cnt = 0;  /* H750心跳计数器 (主控板用) */
volatile uint8_t  serial_control_active = 0; /* 串口控制模式标志 (跳过H750心跳检测) */
volatile uint8_t  open_loop_mode = 0;         /* 开环模式: 绕过PID和保护直接控制电机 */

volatile uint8_t  pid_update_flag = 0;
volatile int16_t  current_rpm = 0;
volatile int32_t  current_position = 0;
volatile int16_t  target_rpm = 0;       /* 目标速度 (斜坡前) */
volatile int32_t  target_position = 0;
volatile int16_t  pid_output = 0;
volatile CtrlMode_TypeDef ctrl_mode = CTRL_MODE_SPEED;
volatile uint8_t  prot_status = 0;
static uint8_t    fault_broadcast_sent = 0;  /* 故障是否已广播 (防止重复广播) */

/* ========== PID定时器初始化 (TIM2, 10ms周期) ========== */
void PID_TIMER_Init(void)
{
    TIM_TimeBaseInitType TIM_TimeBaseStruct;
    NVIC_InitType NVIC_InitStructure;
    uint32_t timer_freq;
    uint16_t prescaler;
    uint16_t period;

    RCC_EnableAPB1PeriphClk(PID_TIMER_CLK, ENABLE);

    timer_freq = Clock_GetAPB1TimerFreq();
    prescaler = (uint16_t)(timer_freq / 100000 - 1);  /* 100kHz tick = 10us */
    period    = (uint16_t)(100 * PID_PERIOD_MS) - 1;  /* 10ms = 1000 ticks @ 100kHz */

    TIM_InitTimBaseStruct(&TIM_TimeBaseStruct);
    TIM_TimeBaseStruct.Prescaler = prescaler;
    TIM_TimeBaseStruct.CntMode   = TIM_CNT_MODE_UP;
    TIM_TimeBaseStruct.Period    = period;
    TIM_TimeBaseStruct.ClkDiv    = TIM_CLK_DIV1;
    TIM_TimeBaseStruct.RepetCnt  = 0;
    TIM_InitTimeBase(PID_TIMER_TIM, &TIM_TimeBaseStruct);

    TIM_ConfigArPreload(PID_TIMER_TIM, ENABLE);
    TIM_ConfigInt(PID_TIMER_TIM, TIM_INT_UPDATE, ENABLE);

    /* TIM2优先级1 (低于TIM4的STEP脉冲) */
    NVIC_InitStructure.NVIC_IRQChannel                   = TIM2_IRQn;
    NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority  = 1;
    NVIC_InitStructure.NVIC_IRQChannelSubPriority         = 0;
    NVIC_InitStructure.NVIC_IRQChannelCmd                 = ENABLE;
    NVIC_Init(&NVIC_InitStructure);

    /* 清除可能 pending 的中断标志, 清零计数器, 启动 TIM2 */
    TIM_ClrIntPendingBit(PID_TIMER_TIM, TIM_INT_UPDATE);
    TIM_SetCnt(PID_TIMER_TIM, 0);
    TIM_Enable(PID_TIMER_TIM, ENABLE);
}

/* ========== 主函数 ========== */
int main(void)
{
    uint16_t can_counter = 0;
    uint8_t diag_pin;
    uint8_t motor_status;
    uint8_t prot_flags;

    /* ---- 初始化外设 ---- */
    BSP_Init();               /* 时钟 + 串口 + UID读取 */
    Motor_Init();             /* TMC2209驱动 (STEP/DIR/SPREAD/DIAG) */
    Encoder_Init();           /* AS5047P编码器 (SPI1) */

    /* ---- 读取芯片UID, 查映射表确定板子ID ----
     * 每次上电都打印UID, 方便记录和排查
     * 映射表为空时 BSP_ReadBoardID()返回0, 默认当1号板运行, 不卡死
     */
    can_node_id = BSP_ReadBoardID();

    printf("\r\n\r\n=========================================\r\n");
    printf("  N32G452 Chip UID Reader\r\n");
    printf("=========================================\r\n");
    printf("  UID Addr: 0x%08X, 0x%08X, 0x%08X\r\n",
           UID_BASE_ADDR1, UID_BASE_ADDR2, UID_BASE_ADDR3);
    BSP_PrintUID();
    printf("-----------------------------------------\r\n");
    if (can_node_id == 0)
    {
        printf("  UID Status: NOT MAPPED!\r\n");
        printf("  >> Default to Board ID=1 (MASTER)\r\n");
        printf("  >> Fill UID into uid_map in bsp.c\r\n");
        can_node_id = 1;  /* 默认当1号板, 不卡死 */
    }
    else
    {
        printf("  UID Status: MAPPED OK\r\n");
        printf("  >> Board ID = %d\r\n", can_node_id);
    }
    printf("=========================================\r\n\r\n");

    CAN_Comm_Init();          /* CAN 1Mbps (can_node_id已就绪) */
    Protection_Init();        /* 保护模块 */

    /* ---- 初始化运动学模块 ----
     * 参数: 轮子半径(mm), 轴距一半(mm), 轮距一半(mm), 最大转速(RPM)
     * 每块板子都有运动学计算能力, 收到底盘命令时本地计算
     */
    Kinematics_Init(CHASSIS_WHEEL_RADIUS_MM,
                    CHASSIS_WHEELBASE_HALF_MM,
                    CHASSIS_TRACK_HALF_MM,
                    (float)MOTOR_MAX_RPM);

    /* ---- 初始化PID ----
     * 速度环: 输入=RPM误差, 输出=目标RPM(限幅±MOTOR_MAX_RPM)
     * 位置环: 输入=位置误差(编码器计数), 输出=目标RPM(限幅±MOTOR_MAX_RPM) */
    PID_Init(&speed_pid,
             SPEED_PID_KP, SPEED_PID_KI, SPEED_PID_KD,
             -(float)MOTOR_MAX_RPM, (float)MOTOR_MAX_RPM,
             SPEED_PID_INTEGRAL_LIMIT,
             PID_PERIOD_S);

    PID_Init(&pos_pid,
             POS_PID_KP, POS_PID_KI, POS_PID_KD,
             -(float)MOTOR_MAX_RPM, (float)MOTOR_MAX_RPM,
             POS_PID_INTEGRAL_LIMIT,
             PID_PERIOD_S);

    /* ---- 初始化速度斜坡 ---- */
    SpeedRamp_Init(&speed_ramp,
                   RAMP_ACCEL_RPM_PER_S,
                   RAMP_DECEL_RPM_PER_S,
                   PID_PERIOD_S);

    /* ---- 判断是否为主控板 ----
     * 1号板 = 主控板: 负责运动学解算 + 全局斜坡 + 同步广播
     * 2~4号板 = 从控板: 只接收同步速度, 做PID闭环 */
    is_master_board = (can_node_id == BOARD_ID_MASTER) ? 1 : 0;

    if (is_master_board)
    {
        uint8_t i;
        /* 主控板: 初始化4路全局斜坡 */
        for (i = 0; i < 4; i++)
        {
            SpeedRamp_Init(&global_ramp[i],
                           RAMP_ACCEL_RPM_PER_S,
                           RAMP_DECEL_RPM_PER_S,
                           PID_PERIOD_S);
        }
    }

    /* ---- 启动PID定时器 ---- */
    PID_TIMER_Init();

    /* ---- 硬件自检 (关键!) ---- */
    {
        uint8_t diag_val;
        uint16_t enc_angle;
        volatile uint32_t i;
        uint32_t t4_before;

        printf("\r\n--- Hardware Self-Test ---\r\n");

        /* 1. TMC2209 DIAG引脚检测 */
        diag_val = Motor_ReadDiag();
        printf("  TMC2209 DIAG: %s (PB8=%s)\r\n",
               diag_val ? "FAULT(LOW)" : "OK(HIGH)",
               diag_val ? "LOW=ERR" : "HIGH=OK");
        if (diag_val)
            printf("    -> ERROR: DIAG LOW = TMC2209 FAULT\r\n"
                   "       Check: ENN to GND? VM power? Motor wiring?\r\n");

        /* 2. 编码器SPI通信检测 (实际读取一次) */
        Encoder_GetRPM();  /* 触发一次SPI读取并更新error_flag */
        enc_angle = Encoder_GetCurrentAngle();
        printf("  Encoder SPI:  %s (angle=%u)\r\n",
               Encoder_GetErrorFlag() ? "FAILED" : "OK",
               enc_angle);
        if (Encoder_GetErrorFlag())
            printf("    -> ERROR: Encoder SPI communication failed\r\n"
                   "       Check: SPI wiring? Encoder power? Magnet position?\r\n");

        /* 3. TIM4 STEP中断测试: 转50ms看中断次数
         * 100RPM @ 1600steps/rev = 100*1600/60 = 2667 step/s
         * TIM4溢出率 = 2*2667 = 5333 Hz
         * 50ms 应该有约 5333 * 0.05 = 266 次中断 */
        t4_before = tim4_isr_count;
        Motor_SetSpeed(100);
        /* 简单忙等 ~50ms @ 144MHz */
        for (i = 0; i < 1440000; i++)
            ;
        Motor_Stop();
        printf("  TIM4 STEP ISR: %lu interrupts (~50ms @ 100RPM)\r\n",
               tim4_isr_count - t4_before);
        if (tim4_isr_count == t4_before)
            printf("    -> ERROR: TIM4中断没有触发!\r\n"
                   "       Check: TIM4时钟? NVIC? STEP GPIO配置?\r\n");
        else if (tim4_isr_count - t4_before < 50)
            printf("    -> WARN: 中断次数偏少, 可能频率计算有误\r\n");

        printf("--------------------------\r\n\r\n");
    }

    /* ---- 打印系统配置 (调试用) ---- */
    printf("=== N32G452 Mecanum Motor Controller ===\r\n");
    BSP_PrintUID();
    printf("  Board ID:     %d (", can_node_id);
    switch (can_node_id)
    {
        case 1: printf("LF-LeftFront"); break;
        case 2: printf("RF-RightFront"); break;
        case 3: printf("LR-LeftRear"); break;
        case 4: printf("RR-RightRear"); break;
        default: printf("Unknown"); break;
    }
    printf(") - %s\r\n", is_master_board ? "MASTER" : "SLAVE");
    printf("  CAN ID:       0x%03X (Tx) / 0x%03X (Rx)\r\n",
           CAN_ID_DATA_BASE + can_node_id,
           CAN_ID_CMD_BASE + can_node_id);
    Kinematics_PrintConfig();
    printf("  Speed Ramp:   accel=%.0f RPM/s, decel=%.0f RPM/s\r\n",
           RAMP_ACCEL_RPM_PER_S, RAMP_DECEL_RPM_PER_S);
    printf("  Speed PID:    Kp=%.3f, Ki=%.3f, Kd=%.3f\r\n",
           SPEED_PID_KP, SPEED_PID_KI, SPEED_PID_KD);
    printf("  Position PID: Kp=%.3f, Ki=%.3f, Kd=%.3f\r\n",
           POS_PID_KP, POS_PID_KI, POS_PID_KD);
    printf("=========================================\r\n\r\n");

    /* ---- 设置初始状态 (速度模式, 停止, PID闭环) ---- */
    ctrl_mode  = CTRL_MODE_SPEED;
    target_rpm = 0;
    open_loop_mode = 0;         /* PID闭环模式 */
    serial_control_active = 0;  /* 默认CAN控制模式, 串口发命令后激活 */
    SpeedRamp_SetTarget(&speed_ramp, 0.0f);

    printf("=== Serial Debug Commands ===\r\n");
    printf("  PID mode:  100=100RPM, -100=reverse, 0=stop\r\n");
    printf("  o100=open-loop 100RPM (bypass PID, for debug)\r\n");
    printf("  o0=stop, 999=clear prot, 998=force stop\r\n");
    printf("==========================================\r\n\r\n");

    /* ---- 主循环 ---- */
    while (1)
    {
        /* ====== Serial debug command ======
         *   100   -> PID mode, 100 RPM
         *   -100  -> PID mode, -100 RPM
         *   0     -> stop
         *   999   -> clear protection
         *   998   -> force stop
         *   o100  -> OPEN-LOOP 100 RPM (bypass PID, for debug)
         *   o0    -> open-loop stop
         *   o-100 -> open-loop reverse
         */
        if (UART_HasCommand())
        {
            const char *cmd = UART_GetCommand();

            if (cmd[0] == 'o' || cmd[0] == 'O')
            {
                /* === Open-loop mode: bypass PID and protection === */
                int speed = atoi(cmd + 1);
                open_loop_mode = 1;
                serial_control_active = 1;
                h750_heartbeat_cnt = 0;
                target_rpm = (int16_t)speed;
                if (speed == 0)
                    Motor_Stop();
                printf("OPEN-LOOP: %d RPM (no PID, no protection)\r\n", speed);
            }
            else
            {
                /* === Normal PID mode === */
                int speed = atoi(cmd);
                open_loop_mode = 0;
                serial_control_active = 1;
                h750_heartbeat_cnt = 0;

                if (speed == 999)
                {
                    Protection_Clear();
                    PID_Reset(&speed_pid);
                    PID_Reset(&pos_pid);
                    target_rpm = 0;
                    ctrl_mode = CTRL_MODE_SPEED;
                    SpeedRamp_SetTarget(&speed_ramp, 0.0f);
                    if (is_master_board && !serial_control_active)
                    {
                        uint8_t j;
                        for (j = 0; j < 4; j++)
                            SpeedRamp_SetTarget(&global_ramp[j], 0.0f);
                    }
                    printf("[OK] Protection cleared, motor enabled\r\n");
                }
                else if (speed == 998)
                {
                    target_rpm = 0;
                    Motor_Stop();
                    PID_Reset(&speed_pid);
                    SpeedRamp_Stop(&speed_ramp);
                    if (is_master_board && !serial_control_active)
                    {
                        uint8_t j;
                        for (j = 0; j < 4; j++)
                            SpeedRamp_Stop(&global_ramp[j]);
                    }
                    printf("[OK] Motor force stopped\r\n");
                }
                else
                {
                    /* 设置速度前先检查保护状态 */
                    if (prot_status & (PROT_STALL | PROT_OVERSPEED |
                        PROT_TMC_DIAG | PROT_ENCODER_ERR |
                        PROT_EXTERNAL_FAULT | PROT_GLOBAL_DISABLE))
                    {
                        printf("[WARN] Motor LOCKED by protection! ");
                        printf("prot=0x%02X\r\n", prot_status);
                        if (prot_status & PROT_ENCODER_ERR)
                            printf("  -> ENCODER ERROR: check SPI wiring\r\n");
                        if (prot_status & PROT_TMC_DIAG)
                            printf("  -> TMC DIAG: check ENN/VM/motor wiring\r\n");
                        if (prot_status & PROT_STALL)
                            printf("  -> STALL: motor stuck or no encoder signal\r\n");
                        printf("  Send 999 to clear protection, or use oXXX for open-loop\r\n");
                    }
                    else
                    {
                        target_rpm = (int16_t)speed;
                        SpeedRamp_SetTarget(&speed_ramp, (float)speed);
                        printf("[OK] PID mode: target=%d RPM\r\n", speed);
                    }
                }
            }
        }

        if (pid_update_flag)
        {
            pid_update_flag = 0;

            /* 读取DIAG引脚用于保护检测/显示 */
            diag_pin = Motor_ReadDiag();

            /* ====== 开环模式: 跳过保护检查, 只打印调试信息 ====== */
            if (open_loop_mode)
            {
                if (++can_counter >= CAN_TX_DIVIDER)
                {
                    can_counter = 0;
                    printf("OPEN tgt=%d rpm=%d diag=%d t4isr=%lu\r\n",
                           target_rpm, current_rpm, diag_pin,
                           tim4_isr_count);
                }
                continue;
            }

            /* ============================================================
             *  主控板(1号板): H750心跳超时检测 + 全局同步斜坡计算 + 广播
             *  从控板(2~4号): 跳过, 直接用CAN收到的0x310同步速度
             *
             *  串口控制模式(serial_control_active=1)下:
             *    - 主控板: 跳过全局斜坡, 直接用串口设置的target_rpm
             *             (因为串口是单电机调试, 不需要4轮同步)
             *    - 从控板: 保持用CAN收到的0x310同步速度
             * ============================================================ */
            if (is_master_board && !serial_control_active)
            {
                int16_t sync_rpm[4];
                uint8_t i;

                /* H750心跳超时检测 */
                if (++h750_heartbeat_cnt >= H750_HEARTBEAT_TIMEOUT)
                {
                    /* 超时: 4轮目标速度全部置0, 斜坡会平滑减速到0 */
                    for (i = 0; i < 4; i++)
                        SpeedRamp_SetTarget(&global_ramp[i], 0.0f);
                    /* 不广播故障, 只平滑停车 */
                }

                /* 步进4路全局斜坡 */
                for (i = 0; i < 4; i++)
                {
                    SpeedRamp_Step(&global_ramp[i]);
                    sync_rpm[i] = (int16_t)SpeedRamp_GetCurrent(&global_ramp[i]);
                }

                /* 广播4轮同步速度 (所有板子收到后同步执行) */
                CAN_SendSyncSpeed(sync_rpm[0], sync_rpm[1],
                                  sync_rpm[2], sync_rpm[3]);

                /* 主控板自己也用全局斜坡的速度 (本板ID对应轮子)
                 * 注意: 这会覆盖CAN设置的target_rpm, 因为全局斜坡才是
                 *       主控板的"真"目标速度 (保证4轮同步) */
                target_rpm = sync_rpm[can_node_id - 1];
                SpeedRamp_SetCurrent(&speed_ramp,
                                     (float)sync_rpm[can_node_id - 1]);
            }

            /* 保护检查 (堵转/超速/DIAG/编码器/限位/超时)
             * 注意: 用斜坡后的实际目标速度做堵转判断 */
            prot_status = Protection_Check(
                               (int16_t)SpeedRamp_GetCurrent(&speed_ramp),
                               current_rpm,
                               diag_pin,
                               Encoder_GetErrorFlag(),
                               current_position,
                               (uint8_t)ctrl_mode,
                               target_position);

            /* ============================================================
             *  保护处理
             * ============================================================
             * 限位保护比较特殊:
             *   - 到达正限位: 禁止正转, 但允许反转退出
             *   - 到达负限位: 禁止反转, 但允许正转退出
             * 其他保护 (堵转/超速/DIAG/编码器/超时): 完全停止, 需手动清除
             * ============================================================ */
            {
                uint8_t lock_prot = prot_status & (PROT_STALL | PROT_OVERSPEED |
                                   PROT_TMC_DIAG | PROT_ENCODER_ERR |
                                   PROT_MOTION_TIMEOUT | PROT_EXTERNAL_FAULT |
                                   PROT_GLOBAL_DISABLE);
                uint8_t limit_prot = prot_status & PROT_POS_LIMIT;

                /* 本板自身触发的故障 (非外部故障, 非全局失能) */
                uint8_t local_fault = prot_status & (PROT_STALL | PROT_OVERSPEED |
                                      PROT_TMC_DIAG | PROT_ENCODER_ERR |
                                      PROT_MOTION_TIMEOUT);

                if (lock_prot)
                {
                    /* 锁死型保护: 完全停止电机 */
                    Motor_Stop();
                    PID_Reset(&speed_pid);
                    PID_Reset(&pos_pid);
                    SpeedRamp_Stop(&speed_ramp);

                    /* 主控板: 同时停止4路全局斜坡 (防止继续广播速度) */
                    if (is_master_board)
                    {
                        uint8_t i;
                        for (i = 0; i < 4; i++)
                            SpeedRamp_Stop(&global_ramp[i]);
                    }

                    /* 如果是本板自身故障, 且还没广播过, 广播到CAN总线
                     * 让其他3块板子也同步停机 */
                    if (local_fault && !fault_broadcast_sent)
                    {
                        uint8_t broadcast_flags = 0;
                        if (prot_status & PROT_STALL)          broadcast_flags |= PROT_FLAG_STALL;
                        if (prot_status & PROT_OVERSPEED)      broadcast_flags |= PROT_FLAG_OVERSPEED;
                        if (prot_status & PROT_TMC_DIAG)       broadcast_flags |= PROT_FLAG_TMC_DIAG;
                        if (prot_status & PROT_MOTION_TIMEOUT) broadcast_flags |= PROT_FLAG_MOTION_TIMEOUT;
                        if (prot_status & PROT_ENCODER_ERR)    broadcast_flags |= PROT_FLAG_ENCODER;

                        fault_broadcast_sent = 1;
                        CAN_SendFaultBroadcast(can_node_id, broadcast_flags);
                    }
                }
                else
                {
                    /* 没有锁死型保护, 重置广播标志 (允许下次故障再次广播) */
                    fault_broadcast_sent = 0;
                }

                if (limit_prot)
                {
                    /* 限位保护: 只禁止向限位方向继续运动
                     * 允许反向退出限位, 所以不调用 Motor_Stop()
                     * 由PID在TIM2中断里自行处理 (目标速度被限制)
                     *
                     * 这里复位PID防止积分累积 */
                    PID_Reset(&speed_pid);
                    PID_Reset(&pos_pid);
                }
            }

            /* 构造状态和保护标志 */
            if (Protection_IsActive())
            {
                motor_status = MOTOR_STATUS_PROTECT;
                prot_flags = 0;
                if (prot_status & PROT_STALL)          prot_flags |= PROT_FLAG_STALL;
                if (prot_status & PROT_OVERSPEED)      prot_flags |= PROT_FLAG_OVERSPEED;
                if (prot_status & PROT_TMC_DIAG)       prot_flags |= PROT_FLAG_TMC_DIAG;
                if (prot_status & PROT_POS_LIMIT)      prot_flags |= PROT_FLAG_POS_LIMIT;
                if (prot_status & PROT_MOTION_TIMEOUT) prot_flags |= PROT_FLAG_MOTION_TIMEOUT;
                if (prot_status & PROT_ENCODER_ERR)    prot_flags |= PROT_FLAG_ENCODER;
                if (prot_status & PROT_EXTERNAL_FAULT) prot_flags |= 0x40;  /* 外部故障 */
                if (prot_status & PROT_GLOBAL_DISABLE) prot_flags |= 0x20;  /* 全局失能 */
            }
            else if (target_rpm > 0)
            {
                motor_status = MOTOR_STATUS_CW;
                prot_flags = 0;
            }
            else if (target_rpm < 0)
            {
                motor_status = MOTOR_STATUS_CCW;
                prot_flags = 0;
            }
            else
            {
                motor_status = MOTOR_STATUS_STOPPED;
                prot_flags = 0;
            }

            /* ============================================================
             *  主控板: 更新自身状态到汇总数组, 老化计数器递增
             * ============================================================ */
            if (is_master_board)
            {
                uint8_t k;
                /* 更新本板(LF)状态 */
                motor_status_all[0].rpm        = current_rpm;
                motor_status_all[0].target_rpm = (int16_t)SpeedRamp_GetCurrent(&speed_ramp);
                motor_status_all[0].angle      = Encoder_GetCurrentAngle();
                motor_status_all[0].status     = motor_status;
                motor_status_all[0].prot_flags = prot_flags;
                motor_status_all[0].valid      = 1;
                motor_status_all[0].age        = 0;

                /* 其他3块板子的状态老化计数+1 */
                for (k = 1; k < 4; k++)
                {
                    if (motor_status_all[k].age < 0xFFFF)
                        motor_status_all[k].age++;
                }
            }

            /* 编码器错误标志 (瞬时错误也要上报, 便于观察通信质量) */
            if (Encoder_GetErrorFlag() && !(prot_flags & PROT_FLAG_ENCODER))
                prot_flags |= PROT_FLAG_ENCODER;

            /* CAN数据发送 (分频) */
            if (++can_counter >= CAN_TX_DIVIDER)
            {
                can_counter = 0;
                CAN_SendMotorData(
                    current_rpm,
                    (int16_t)SpeedRamp_GetCurrent(&speed_ramp),
                    Encoder_GetCurrentAngle(),
                    motor_status,
                    prot_flags);

                /* ============================================================
                 *  主控板: 串口打印4轮汇总状态 (调试用)
                 * ============================================================ */
                if (is_master_board)
                {
                    uint8_t k;
                    const char *wheel_name[4] = {"LF", "RF", "LR", "RR"};

                    printf("=== 4-Wheel Status ===\r\n");
                    for (k = 0; k < 4; k++)
                    {
                        printf("  %s: tgt=%d rpm=%d ang=%u st=%d prot=0x%02X age=%d",
                               wheel_name[k],
                               motor_status_all[k].target_rpm,
                               motor_status_all[k].rpm,
                               motor_status_all[k].angle,
                               motor_status_all[k].status,
                               motor_status_all[k].prot_flags,
                               motor_status_all[k].age);
                        if (motor_status_all[k].age > 30)
                            printf(" [STALE!]");
                        if (!motor_status_all[k].valid)
                            printf(" [NO DATA!]");
                        printf("\r\n");
                    }
                    printf("======================\r\n");
                }
                else
                {
                    /* 从控板: 只打印本板状态 */
                    printf("tgt=%d rpm=%d out=%d pos=%ld prot=0x%02X diag=%d\r\n",
                           (int16_t)SpeedRamp_GetCurrent(&speed_ramp),
                           current_rpm, pid_output,
                           (long)current_position,
                           prot_status, diag_pin);
                }
            }
        }
    }
}
