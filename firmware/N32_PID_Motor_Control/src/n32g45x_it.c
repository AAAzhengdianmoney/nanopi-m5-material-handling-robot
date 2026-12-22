#include "n32g45x_it.h"
#include "main.h"

/* ============================================================
 *  中断服务程序
 * ============================================================
 * 优先级:
 *   TIM4 (STEP脉冲)   - 抢占级0 (最高)
 *   TIM2 (PID控制)    - 抢占级1
 *   CAN_RX0 (CAN接收) - 抢占级2
 * ============================================================ */

/* ========== 系统异常处理 ========== */
void NMI_Handler(void)            {}
void HardFault_Handler(void)      { while (1) {} }
void MemManage_Handler(void)      { while (1) {} }
void BusFault_Handler(void)       { while (1) {} }
void UsageFault_Handler(void)     { while (1) {} }
void SVC_Handler(void)            {}
void DebugMon_Handler(void)       {}
void PendSV_Handler(void)         {}
void SysTick_Handler(void)        {}

/* ========== TIM4 ISR: STEP脉冲生成 ==========
 * 优先级0 - 最高, STEP脉冲不能被延迟
 * 定时器溢出时翻转STEP引脚, 上升沿触发TMC2209微步
 * 原子PBSC/PBC操作, 无函数调用开销
 */
volatile uint32_t tim4_isr_count = 0;  /* 调试: TIM4中断计数 */

void TIM4_IRQHandler(void)
{
    if (TIM_GetIntStatus(MOTOR_STEP_TIM, TIM_INT_UPDATE) != RESET)
    {
        TIM_ClrIntPendingBit(MOTOR_STEP_TIM, TIM_INT_UPDATE);

        tim4_isr_count++;  /* 调试: 计数中断次数 */

        if (MOTOR_STEP_GPIO->POD & MOTOR_STEP_PIN)
            MOTOR_STEP_GPIO->PBC  = MOTOR_STEP_PIN;   /* HIGH -> LOW */
        else
            MOTOR_STEP_GPIO->PBSC = MOTOR_STEP_PIN;   /* LOW -> HIGH = STEP! */
    }
}

/* ========== TIM2 ISR: PID控制循环 (10ms = 100Hz) ==========
 * 优先级1
 *
 * 控制流程:
 *   1. 读取编码器 -> 速度(RPM) + 位置(累计角度)
 *   2. 速度斜坡步进 -> 平滑的目标速度
 *   3. 保护状态下不执行PID
 *   4. 位置模式: 位置环(外环) -> 速度环(内环)
 *      速度模式: 直接速度环
 *   5. 速度环计算 -> 输出到电机
 *   6. 设置更新标志
 */
void TIM2_IRQHandler(void)
{
    float speed_target;
    float pid_out;
    float ramped_target;
    uint8_t lock_prot;   /* 锁死型保护 */
    uint8_t limit_prot;  /* 限位保护 */
    int8_t  limit_dir;   /* 限位方向 */

    if (TIM_GetIntStatus(PID_TIMER_TIM, TIM_INT_UPDATE) != RESET)
    {
        TIM_ClrIntPendingBit(PID_TIMER_TIM, TIM_INT_UPDATE);

        /* ====== 开环模式: 绕过PID和保护, 直接控制电机 ======
         * 用于无编码器或无DIAG的单板调试
         * 串口发 o100 = 开环100RPM正转, o0 = 停, o-100 = 反转
         */
        if (open_loop_mode)
        {
            current_rpm      = Encoder_GetRPM();
            current_position = Encoder_GetTotalAngle();
            Motor_SetSpeed(target_rpm);
            pid_output = target_rpm;
            pid_update_flag = 1;
            return;
        }

        /* 1. 读取编码器 (同时更新速度和累计位置) */
        current_rpm      = Encoder_GetRPM();
        current_position = Encoder_GetTotalAngle();

        /* 2. 判断保护类型
         * 锁死型保护: 完全停止, 不执行PID
         * 限位保护: 允许反向运动退出, 继续执行PID但钳制方向
         */
        lock_prot = (prot_status & (PROT_STALL | PROT_OVERSPEED |
                      PROT_TMC_DIAG | PROT_ENCODER_ERR | PROT_MOTION_TIMEOUT |
                      PROT_EXTERNAL_FAULT | PROT_GLOBAL_DISABLE))
                    ? 1 : 0;
        limit_prot = (prot_status & PROT_POS_LIMIT) ? 1 : 0;
        limit_dir = Protection_GetLimitDirection();

        if (lock_prot)
        {
            /* 锁死型保护: 停止输出, 不执行PID */
            pid_output = 0;
            pid_update_flag = 1;
            return;
        }

        /* 3. 速度斜坡步进 */
        SpeedRamp_SetTarget(&speed_ramp, (float)target_rpm);
        ramped_target = SpeedRamp_Step(&speed_ramp);

        /* 4. 根据控制模式计算目标速度 */
        if (ctrl_mode == CTRL_MODE_POSITION)
        {
            /* 位置环: 输入=目标位置vs实际位置, 输出=目标速度(RPM) */
            speed_target = PID_Calculate(&pos_pid,
                                          (float)target_position,
                                          (float)current_position);
        }
        else
        {
            /* 速度模式: 使用斜坡后的目标速度 */
            speed_target = ramped_target;
        }

        /* 5. 限位保护: 钳制速度方向
         * 正向限位 (limit_dir=1): 不能继续正转, speed_target<=0才允许
         * 负向限位 (limit_dir=-1): 不能继续反转, speed_target>=0才允许
         */
        if (limit_prot)
        {
            if (limit_dir == 1 && speed_target > 0)
            {
                /* 正向限位, 但目标还是正转 -> 钳制为0, 禁止继续正转 */
                speed_target = 0;
            }
            else if (limit_dir == -1 && speed_target < 0)
            {
                /* 负向限位, 但目标还是反转 -> 钳制为0, 禁止继续反转 */
                speed_target = 0;
            }
        }

        /* 6. 速度环: 输入=目标速度vs实际速度, 输出=目标RPM */
        pid_out = PID_Calculate(&speed_pid,
                                speed_target,
                                (float)current_rpm);
        pid_output = (int16_t)pid_out;

        /* 7. 输出到电机 */
        Motor_SetSpeed(pid_output);

        /* 8. 标记更新 */
        pid_update_flag = 1;
    }
}

/* ========== CAN1 RX0 ISR (FIFO0消息接收) ==========
 * 优先级2
 *
 * 支持的CAN命令:
 *
 * 1. ID=0x200 (广播) 或 ID=0x200+ID (单板命令) - 速度命令:
 *    Data[0..1]: 目标RPM (int16, 小端)
 *    Data[2]:    控制模式 (0=速度, 1=位置)
 *    Data[3]:    cmd_flags (bit0=清除保护)
 *    Data[4..7]: 目标位置 (int32, 小端, 位置模式时有效)
 *
 * 2. ID=0x300 - 麦克纳姆轮底盘运动命令:
 *    Data[0..1]: vx (int16, mm/s, 正=前进)
 *    Data[2..3]: vy (int16, mm/s, 正=向左)
 *    Data[4..5]: omega (int16, mrad/s, 正=逆时针左转)
 *    Data[6]:    cmd_flags (bit0=清保护, bit1=急停)
 *    Data[7]:    保留
 *
 * 3. ID=0x400+ID - PID参数设置:
 *    Data[0]:   pid_select (0=速度环, 1=位置环)
 *    Data[1]:   cmd_flags (bit0=应用, bit1=复位, bit2=读请求)
 *    Data[2~3]: Kp (int16 小端, 放大1000倍)
 *    Data[4~5]: Ki (int16 小端, 放大1000倍)
 *    Data[6~7]: Kd (int16 小端, 放大1000倍)
 *
 * 3. ID=0x310 - 4轮同步速度广播 (主控板下发, 所有板同步执行):
 *    Data[0..1]: rpm_LF (int16, 小端)
 *    Data[2..3]: rpm_RF (int16, 小端)
 *    Data[4..5]: rpm_LR (int16, 小端)
 *    Data[6..7]: rpm_RR (int16, 小端)
 *
 * 4. ID=0x400+ID - PID参数设置:
 *    Data[0]:   pid_select (0=速度环, 1=位置环)
 *    Data[1]:   cmd_flags (bit0=应用, bit1=复位, bit2=读请求)
 *    Data[2~3]: Kp (int16 小端, 放大1000倍)
 *    Data[4~5]: Ki (int16 小端, 放大1000倍)
 *    Data[6~7]: Kd (int16 小端, 放大1000倍)
 *
 * 5. ID=0x600 - 故障广播 (任一板故障, 所有板同步停机):
 *    Data[0]: source_node_id (故障源节点ID)
 *    Data[1]: fault_flags (故障标志)
 *
 * 6. ID=0x700 - 全局控制命令:
 *    Data[0]: ctrl_cmd (0x01=使能, 0x02=失能, 0x03=故障复位)
 */
void USB_LP_CAN1_RX0_IRQHandler(void)
{
    CanRxMessage RxMessage;
    uint16_t cmd_id;
    uint16_t pid_cmd_id;
    int16_t  vx, vy, omega;
    uint8_t  cmd_flags;
    int16_t  wheel_rpm[4];
    int16_t  kp_x1000, ki_x1000, kd_x1000;
    float    kp, ki, kd;
    PID_TypeDef *pid_ptr;

    CAN_ReceiveMessage(CAN1, CAN_FIFO0, &RxMessage);

    /* 只处理标准帧 */
    if (RxMessage.IDE != CAN_ID_STD)
        return;

    cmd_id     = CAN_ID_CMD_BASE + can_node_id;
    pid_cmd_id = CAN_ID_PID_BASE + can_node_id;

    /* ============================================================
     *  1. 速度命令 (广播或单板)
     * ============================================================ */
    if ((RxMessage.StdId == CAN_ID_CMD_BROADCAST ||
         RxMessage.StdId == cmd_id) && RxMessage.DLC >= 2)
    {
        /* 目标RPM (int16 little-endian) */
        target_rpm = (int16_t)(
            (uint16_t)RxMessage.Data[0] |
            ((uint16_t)RxMessage.Data[1] << 8)
        );

        /* 控制模式 */
        if (RxMessage.DLC >= 3)
        {
            ctrl_mode = (RxMessage.Data[2] == 1) ?
                         CTRL_MODE_POSITION : CTRL_MODE_SPEED;
        }

        /* cmd_flags: 清除保护 */
        if (RxMessage.DLC >= 4)
        {
            if (RxMessage.Data[3] & 0x01)
            {
                Protection_Clear();
                PID_Reset(&speed_pid);
                PID_Reset(&pos_pid);
            }
        }

        /* 目标位置 (位置模式用, int32 little-endian) */
        if (RxMessage.DLC >= 8 && ctrl_mode == CTRL_MODE_POSITION)
        {
            target_position = (int32_t)(
                (uint32_t)RxMessage.Data[4] |
                ((uint32_t)RxMessage.Data[5] << 8) |
                ((uint32_t)RxMessage.Data[6] << 16) |
                ((uint32_t)RxMessage.Data[7] << 24)
            );
            /* 新目标位置, 重置运动超时计时器 */
            Protection_ResetMotionTimer();
        }

        /* 速度模式下, 更新斜坡目标 (位置模式由位置环自己输出速度) */
        if (ctrl_mode == CTRL_MODE_SPEED)
        {
            SpeedRamp_SetTarget(&speed_ramp, (float)target_rpm);
        }

        return;
    }

    /* ============================================================
     *  2. 麦克纳姆轮底盘运动命令 (ID=0x300)
     * ============================================================
     * 注意: 只有主控板(1号板)处理此命令
     *       从控板忽略, 等待主控板的0x310同步速度帧
     *       这样保证4轮斜坡完全同步
     * ============================================================ */
    if (RxMessage.StdId == CAN_ID_CHASSIS_CMD && RxMessage.DLC >= 6)
    {
        /* 非主控板不处理底盘命令, 等待主控板的同步速度广播 */
        if (can_node_id != BOARD_ID_MASTER)
            return;

        /* 主控板收到H750命令, 重置心跳计数器, 切换回CAN控制模式 */
        {
            extern volatile uint16_t h750_heartbeat_cnt;
            extern volatile uint8_t serial_control_active;
            extern volatile uint8_t open_loop_mode;
            h750_heartbeat_cnt = 0;
            serial_control_active = 0;
            open_loop_mode = 0;
        }

        /* 解析 vx, vy, omega */
        vx = (int16_t)(
            (uint16_t)RxMessage.Data[0] |
            ((uint16_t)RxMessage.Data[1] << 8)
        );
        vy = (int16_t)(
            (uint16_t)RxMessage.Data[2] |
            ((uint16_t)RxMessage.Data[3] << 8)
        );
        omega = (int16_t)(
            (uint16_t)RxMessage.Data[4] |
            ((uint16_t)RxMessage.Data[5] << 8)
        );

        /* 标志位 */
        cmd_flags = (RxMessage.DLC >= 7) ? RxMessage.Data[6] : 0;

        /* 急停: 立即停止 */
        if (cmd_flags & CHASSIS_CMD_EMERGENCY)
        {
            extern SpeedRamp_TypeDef global_ramp[4];
            uint8_t i;

            target_rpm = 0;
            SpeedRamp_Stop(&speed_ramp);
            /* 主控板: 同时停止4路全局斜坡 */
            for (i = 0; i < 4; i++)
                SpeedRamp_Stop(&global_ramp[i]);
            Motor_Stop();
            PID_Reset(&speed_pid);
            PID_Reset(&pos_pid);
            return;
        }

        /* 清除保护 */
        if (cmd_flags & CHASSIS_CMD_CLEAR_PROT)
        {
            Protection_Clear();
            PID_Reset(&speed_pid);
            PID_Reset(&pos_pid);
        }

        /* 麦克纳姆轮逆运动学: 底盘速度 -> 4轮速度 */
        Kinematics_Inverse((float)vx, (float)vy, (float)omega, wheel_rpm);

        /* 主控板: 设置4路全局斜坡的目标速度
         * 全局斜坡每PID周期步进一次, 然后通过0x310广播给所有板子
         * 这样4轮速度完全同步 */
        {
            extern SpeedRamp_TypeDef global_ramp[4];
            uint8_t i;

            for (i = 0; i < 4; i++)
                SpeedRamp_SetTarget(&global_ramp[i], (float)wheel_rpm[i]);
        }

        /* 主控板自己也设为速度模式 */
        ctrl_mode = CTRL_MODE_SPEED;

        return;
    }

    /* ============================================================
     *  3. 4轮同步速度广播 (ID=0x310) - 主控板每10ms下发一次
     * ============================================================
     * 所有板子(包括主控板自己)收到后, 直接用对应轮子的速度作为PID目标
     * 跳过本地运动学和斜坡, 保证4轮完全同步
     * ============================================================ */
    if (RxMessage.StdId == CAN_ID_SYNC_SPEED && RxMessage.DLC >= 8)
    {
        int16_t rpm_lf, rpm_rf, rpm_lr, rpm_rr;
        int16_t my_sync_rpm;

        /* 解析4轮速度 (int16 little-endian) */
        rpm_lf = (int16_t)(
            (uint16_t)RxMessage.Data[0] |
            ((uint16_t)RxMessage.Data[1] << 8)
        );
        rpm_rf = (int16_t)(
            (uint16_t)RxMessage.Data[2] |
            ((uint16_t)RxMessage.Data[3] << 8)
        );
        rpm_lr = (int16_t)(
            (uint16_t)RxMessage.Data[4] |
            ((uint16_t)RxMessage.Data[5] << 8)
        );
        rpm_rr = (int16_t)(
            (uint16_t)RxMessage.Data[6] |
            ((uint16_t)RxMessage.Data[7] << 8)
        );

        /* 根据本板ID取出对应轮子的速度
         * ID=1 -> LF, ID=2 -> RF, ID=3 -> LR, ID=4 -> RR */
        switch (can_node_id)
        {
            case 1: my_sync_rpm = rpm_lf; break;
            case 2: my_sync_rpm = rpm_rf; break;
            case 3: my_sync_rpm = rpm_lr; break;
            case 4: my_sync_rpm = rpm_rr; break;
            default: my_sync_rpm = 0; break;
        }

        /* 直接设置为当前目标速度 (跳过本地斜坡) */
        if (ctrl_mode == CTRL_MODE_SPEED)
        {
            target_rpm = my_sync_rpm;
            SpeedRamp_SetCurrent(&speed_ramp, (float)my_sync_rpm);
        }

        return;
    }

    /* ============================================================
     *  6. 电机状态数据接收 (ID=0x101~0x104)
     * ============================================================
     * 主控板接收所有板子的电机状态, 用于汇总和监控
     * 从控板忽略 (不需要接收其他板的状态)
     * 忽略自己发的状态帧 (主控板自己用本地数据)
     *
     * 帧格式:
     *   Byte 0..1: actual_rpm  (int16, 实际转速)
     *   Byte 2..3: target_rpm  (int16, 目标转速)
     *   Byte 4..5: angle       (uint16, 编码器角度)
     *   Byte 6:    status
     *   Byte 7:    prot_flags
     * ============================================================ */
    if (RxMessage.StdId >= (CAN_ID_DATA_BASE + 1) &&
        RxMessage.StdId <= (CAN_ID_DATA_BASE + 4) &&
        RxMessage.DLC >= 8)
    {
        uint8_t src_id = (uint8_t)(RxMessage.StdId - CAN_ID_DATA_BASE);

        /* 忽略自己发的状态帧 */
        if (src_id != can_node_id)
        {
            uint8_t idx = src_id - 1;  /* 0~3 */
            motor_status_all[idx].rpm        = (int16_t)(
                (uint16_t)RxMessage.Data[0] |
                ((uint16_t)RxMessage.Data[1] << 8));
            motor_status_all[idx].target_rpm = (int16_t)(
                (uint16_t)RxMessage.Data[2] |
                ((uint16_t)RxMessage.Data[3] << 8));
            motor_status_all[idx].angle      = (uint16_t)(
                (uint16_t)RxMessage.Data[4] |
                ((uint16_t)RxMessage.Data[5] << 8));
            motor_status_all[idx].status     = RxMessage.Data[6];
            motor_status_all[idx].prot_flags = RxMessage.Data[7];
            motor_status_all[idx].valid      = 1;
            motor_status_all[idx].age        = 0;
        }

        return;
    }

    /* ============================================================
     *  4. PID参数设置命令 (ID=0x400+ID)
     * ============================================================ */
    if (RxMessage.StdId == pid_cmd_id && RxMessage.DLC >= 8)
    {
        uint8_t pid_sel = RxMessage.Data[0];
        uint8_t pid_cmd = RxMessage.Data[1];

        /* 解析参数 (int16 小端, 放大1000倍) */
        kp_x1000 = (int16_t)(
            (uint16_t)RxMessage.Data[2] |
            ((uint16_t)RxMessage.Data[3] << 8)
        );
        ki_x1000 = (int16_t)(
            (uint16_t)RxMessage.Data[4] |
            ((uint16_t)RxMessage.Data[5] << 8)
        );
        kd_x1000 = (int16_t)(
            (uint16_t)RxMessage.Data[6] |
            ((uint16_t)RxMessage.Data[7] << 8)
        );

        kp = (float)kp_x1000 / 1000.0f;
        ki = (float)ki_x1000 / 1000.0f;
        kd = (float)kd_x1000 / 1000.0f;

        /* 选择PID */
        pid_ptr = (pid_sel == PID_SELECT_POSITION) ? &pos_pid : &speed_pid;

        /* 应用参数 */
        if (pid_cmd & PID_CMD_APPLY)
        {
            pid_ptr->Kp = kp;
            pid_ptr->Ki = ki;
            pid_ptr->Kd = kd;
        }

        /* 复位PID */
        if (pid_cmd & PID_CMD_RESET)
        {
            PID_Reset(pid_ptr);
        }

        /* 读请求: 上报当前参数 */
        if (pid_cmd & PID_CMD_READ_REQ)
        {
            int16_t kp_rep = (int16_t)(pid_ptr->Kp * 1000.0f);
            int16_t ki_rep = (int16_t)(pid_ptr->Ki * 1000.0f);
            int16_t kd_rep = (int16_t)(pid_ptr->Kd * 1000.0f);
            int16_t il_rep = (int16_t)(pid_ptr->integral_limit * 1000.0f);
            CAN_SendPIDData(pid_sel, kp_rep, ki_rep, kd_rep, il_rep);
        }

        return;
    }

    /* ============================================================
     *  4. 故障广播 (ID=0x600) - 任一板故障, 所有板同步停机
     * ============================================================ */
    if (RxMessage.StdId == CAN_ID_FAULT_BROADCAST && RxMessage.DLC >= 2)
    {
        uint8_t source_id = RxMessage.Data[0];

        /* 忽略自己发的故障广播 (自己已经在保护状态了) */
        if (source_id == can_node_id)
            return;

        /* 设置外部故障标志, 立即停机 */
        Protection_SetExternalFault(source_id);
        target_rpm = 0;
        SpeedRamp_Stop(&speed_ramp);
        /* 主控板: 同时停止4路全局斜坡 */
        if (can_node_id == BOARD_ID_MASTER)
        {
            extern SpeedRamp_TypeDef global_ramp[4];
            uint8_t i;
            for (i = 0; i < 4; i++)
                SpeedRamp_Stop(&global_ramp[i]);
        }
        Motor_Stop();
        PID_Reset(&speed_pid);
        PID_Reset(&pos_pid);

        return;
    }

    /* ============================================================
     *  5. 全局控制命令 (ID=0x700) - 统一使能/失能/复位
     * ============================================================ */
    if (RxMessage.StdId == CAN_ID_GLOBAL_CTRL && RxMessage.DLC >= 1)
    {
        uint8_t ctrl_cmd = RxMessage.Data[0];

        switch (ctrl_cmd)
        {
            case GLOBAL_CMD_ENABLE:
                /* 全局使能: 清除全局失能标志, 但不清除其他故障 */
                Protection_SetGlobalEnable();
                break;

            case GLOBAL_CMD_DISABLE:
                /* 全局失能: 立即停止所有电机 */
                Protection_SetGlobalDisable();
                target_rpm = 0;
                SpeedRamp_Stop(&speed_ramp);
                /* 主控板: 同时停止4路全局斜坡 */
                if (can_node_id == BOARD_ID_MASTER)
                {
                    extern SpeedRamp_TypeDef global_ramp[4];
                    uint8_t i;
                    for (i = 0; i < 4; i++)
                        SpeedRamp_Stop(&global_ramp[i]);
                }
                Motor_Stop();
                PID_Reset(&speed_pid);
                PID_Reset(&pos_pid);
                break;

            case GLOBAL_CMD_FAULT_RESET:
                /* 全局故障复位: 清除所有锁死型保护 */
                Protection_Clear();
                PID_Reset(&speed_pid);
                PID_Reset(&pos_pid);
                break;

            default:
                break;
        }

        return;
    }
}
