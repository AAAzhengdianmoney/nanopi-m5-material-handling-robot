#include "protection.h"

/* ========== 内部状态变量 ========== */
static uint8_t  prot_status = PROT_NONE;

/* 计数器 (单位: 检查周期数) */
static uint16_t stall_counter = 0;       /* 堵转计时 */
static uint16_t overspeed_counter = 0;   /* 超速计时 */
static uint16_t diag_counter = 0;        /* DIAG错误计时 */
static uint16_t encoder_err_counter = 0; /* 编码器连续错误计数 */

/* 软件限位 */
static int32_t  pos_limit_min = PROT_POS_LIMIT_MIN_DEFAULT;
static int32_t  pos_limit_max = PROT_POS_LIMIT_MAX_DEFAULT;
static int8_t   limit_direction = 0;     /* 1=正向限位, -1=负向限位, 0=正常 */

/* 运动超时 */
static uint16_t motion_timeout_ms = PROT_MOTION_TIMEOUT_MS_DEFAULT;
static uint16_t motion_timer = 0;       /* 运动计时器 (ms) */

/* 外部故障 (其他板子广播过来的) */
static uint8_t external_fault_source = 0; /* 故障源节点ID */

/* 计数器阈值 = 时间 / 检查周期 */
#define STALL_COUNT_MAX       (PROT_STALL_TIME_MS / PROT_CHECK_PERIOD_MS)
#define OVERSPEED_COUNT_MAX   (PROT_OVERSPEED_TIME_MS / PROT_CHECK_PERIOD_MS)
#define DIAG_COUNT_MAX        (PROT_DIAG_TIME_MS / PROT_CHECK_PERIOD_MS)

/* ========== 保护初始化 ========== */
void Protection_Init(void)
{
    prot_status = PROT_NONE;
    stall_counter = 0;
    overspeed_counter = 0;
    diag_counter = 0;
    encoder_err_counter = 0;

    pos_limit_min = PROT_POS_LIMIT_MIN_DEFAULT;
    pos_limit_max = PROT_POS_LIMIT_MAX_DEFAULT;
    limit_direction = 0;

    motion_timeout_ms = PROT_MOTION_TIMEOUT_MS_DEFAULT;
    motion_timer = 0;
}

/* ========== 保护检查 ==========
 * 在每个PID周期调用 (100Hz = 每10ms一次)
 */
uint8_t Protection_Check(int16_t target_rpm, int16_t actual_rpm,
                         uint8_t diag_pin, uint8_t encoder_err,
                         int32_t position, uint8_t ctrl_mode,
                         int32_t target_pos)
{
    int16_t abs_target;
    int16_t abs_actual;
    int32_t pos_error;
    uint8_t limit_enabled;

    /* 锁死型保护一旦触发就不再检测新故障
     * 包括: 堵转/超速/DIAG/编码器/超时/外部故障/全局失能
     * 限位保护是方向限制型, 不锁死, 允许反向退出
     */
    if (prot_status & (PROT_STALL | PROT_OVERSPEED | PROT_TMC_DIAG |
                       PROT_ENCODER_ERR | PROT_MOTION_TIMEOUT |
                       PROT_EXTERNAL_FAULT | PROT_GLOBAL_DISABLE))
    {
        return prot_status;
    }

    /* 取绝对值 */
    abs_target = (target_rpm >= 0) ? target_rpm : -target_rpm;
    abs_actual = (actual_rpm >= 0) ? actual_rpm : -actual_rpm;

    /* 限位是否启用: min <= max 表示启用 */
    limit_enabled = (pos_limit_min <= pos_limit_max) ? 1 : 0;

    /* ============================================================
     *  1. 堵转检测
     * ============================================================ */
    if (abs_target > PROT_STALL_SPEED_THRESHOLD &&
        abs_actual < PROT_STALL_SPEED_THRESHOLD)
    {
        if (stall_counter < STALL_COUNT_MAX)
            stall_counter++;
        else
            prot_status |= PROT_STALL;
    }
    else
    {
        stall_counter = 0;
    }

    /* ============================================================
     *  2. 超速检测
     * ============================================================ */
    if (abs_actual > PROT_OVERSPEED_THRESHOLD)
    {
        if (overspeed_counter < OVERSPEED_COUNT_MAX)
            overspeed_counter++;
        else
            prot_status |= PROT_OVERSPEED;
    }
    else
    {
        overspeed_counter = 0;
    }

    /* ============================================================
     *  3. TMC2209 DIAG错误检测
     * ============================================================ */
    if (diag_pin)
    {
        if (diag_counter < DIAG_COUNT_MAX)
            diag_counter++;
        else
            prot_status |= PROT_TMC_DIAG;
    }
    else
    {
        diag_counter = 0;
    }

    /* ============================================================
     *  4. 编码器通信故障检测
     * ============================================================ */
    if (encoder_err)
    {
        if (encoder_err_counter < 0xFFFF)
            encoder_err_counter++;

        if (encoder_err_counter >= PROT_ENCODER_ERR_THRESHOLD)
            prot_status |= PROT_ENCODER_ERR;
    }
    else
    {
        encoder_err_counter = 0;
    }

    /* ============================================================
     *  5. 软件限位检测
     * ============================================================
     * 特殊逻辑:
     *   - 限位触发后, 不是完全锁死
     *   - 只禁止继续向限位方向运动, 允许反向退出
     *   - 退出限位后, 限位标志自动清除
     *
     *   - 到达上限: 禁止正转, 允许反转
     *   - 到达下限: 禁止反转, 允许正转
     * ============================================================ */
    if (limit_enabled)
    {
        /* 判断当前是否在限位区 */
        if (position >= pos_limit_max)
        {
            /* 到达正向(最大)限位 */
            limit_direction = 1;
            prot_status |= PROT_POS_LIMIT;
        }
        else if (position <= pos_limit_min)
        {
            /* 到达负向(最小)限位 */
            limit_direction = -1;
            prot_status |= PROT_POS_LIMIT;
        }
        else
        {
            /* 在正常范围内, 清除限位标志 */
            if (prot_status & PROT_POS_LIMIT)
            {
                prot_status &= ~PROT_POS_LIMIT;
                limit_direction = 0;
            }
        }
    }
    else
    {
        /* 限位禁用, 清除标志 */
        if (prot_status & PROT_POS_LIMIT)
        {
            prot_status &= ~PROT_POS_LIMIT;
            limit_direction = 0;
        }
    }

    /* ============================================================
     *  6. 运动超时检测
     * ============================================================
     * 只在位置模式 + 超时已启用 时检测
     * 每次目标变化会调用 ResetMotionTimer 重置计时器
     * 到达目标位置也会自动清除(在位置到达时由上层重置)
     *
     * 逻辑:
     *   - 位置模式下, 如果还没到达目标, 计时器+1
     *   - 到达目标后, 计时器清零
     *   - 计时器超过阈值 -> 触发超时保护
     * ============================================================ */
    if (ctrl_mode == 1 && motion_timeout_ms > 0)
    {
        /* 计算位置误差 */
        pos_error = target_pos - position;
        if (pos_error < 0) pos_error = -pos_error;

        if (pos_error > PROT_POS_REACHED_THRESHOLD)
        {
            /* 还没到达目标, 计时器增加
             * 注意: motion_timer 单位是ms, 检查周期是PROT_CHECK_PERIOD_MS */
            motion_timer += PROT_CHECK_PERIOD_MS;

            if (motion_timer >= motion_timeout_ms)
            {
                /* 超时了! */
                prot_status |= PROT_MOTION_TIMEOUT;
            }
        }
        else
        {
            /* 到达目标了, 清零计时器 */
            motion_timer = 0;
        }
    }
    else
    {
        /* 速度模式或超时禁用, 清零计时器 */
        motion_timer = 0;
    }

    return prot_status;
}

/* ========== 读取保护状态 ========== */
uint8_t Protection_GetStatus(void)
{
    return prot_status;
}

/* ========== 清除保护 ==========
 * 清除所有锁死型保护 (堵转/超速/DIAG/编码器/超时/外部故障)
 * 注意:
 *   - 限位保护不需要手动清除, 反向退出自动恢复
 *   - 全局失能不能通过此函数清除, 必须通过CAN使能命令
 */
void Protection_Clear(void)
{
    /* 清除锁死型保护 */
    prot_status &= ~(PROT_STALL | PROT_OVERSPEED | PROT_TMC_DIAG |
                     PROT_ENCODER_ERR | PROT_MOTION_TIMEOUT |
                     PROT_EXTERNAL_FAULT);

    /* 重置各计数器 */
    stall_counter = 0;
    overspeed_counter = 0;
    diag_counter = 0;
    encoder_err_counter = 0;
    motion_timer = 0;
    external_fault_source = 0;

    /* 注意: 限位保护不在这里清除, 它是自动的
     * 注意: 全局失能不能通过Clear清除 */
}

/* ========== 是否有保护激活 ========== */
uint8_t Protection_IsActive(void)
{
    return (prot_status != PROT_NONE) ? 1 : 0;
}

/* ========== 设置位置限位 ========== */
void Protection_SetPositionLimit(int32_t min, int32_t max)
{
    pos_limit_min = min;
    pos_limit_max = max;

    /* 如果禁用了, 立即清除限位状态 */
    if (min > max)
    {
        prot_status &= ~PROT_POS_LIMIT;
        limit_direction = 0;
    }
}

/* ========== 读取位置限位 ========== */
void Protection_GetPositionLimit(int32_t *min, int32_t *max)
{
    if (min) *min = pos_limit_min;
    if (max) *max = pos_limit_max;
}

/* ========== 获取限位方向 ==========
 * 返回:  1 = 正向限位 (到达最大值, 不能继续正转)
 *       -1 = 负向限位 (到达最小值, 不能继续反转)
 *        0 = 正常, 无限位
 */
int8_t Protection_GetLimitDirection(void)
{
    if (!(prot_status & PROT_POS_LIMIT))
        return 0;
    return limit_direction;
}

/* ========== 设置运动超时 ========== */
void Protection_SetMotionTimeout(uint16_t timeout_ms)
{
    motion_timeout_ms = timeout_ms;
    motion_timer = 0;  /* 设置新值时重置计时器 */

    /* 如果超时设为0 (禁用), 清除超时保护 */
    if (timeout_ms == 0)
        prot_status &= ~PROT_MOTION_TIMEOUT;
}

/* ========== 读取运动超时设置 ========== */
uint16_t Protection_GetMotionTimeout(void)
{
    return motion_timeout_ms;
}

/* ========== 重置运动计时器 ==========
 * 收到新的目标位置时调用, 重新开始计时
 */
void Protection_ResetMotionTimer(void)
{
    motion_timer = 0;
}

/* ========== 设置外部故障 ==========
 * 其他板子广播故障过来时调用
 * source: 故障源节点ID (1~4)
 */
void Protection_SetExternalFault(uint8_t source)
{
    prot_status |= PROT_EXTERNAL_FAULT;
    external_fault_source = source;
}

/* ========== 获取外部故障源 ========== */
uint8_t Protection_GetExternalFaultSource(void)
{
    if (prot_status & PROT_EXTERNAL_FAULT)
        return external_fault_source;
    return 0;
}

/* ========== 清除外部故障 ========== */
void Protection_ClearExternalFault(void)
{
    prot_status &= ~PROT_EXTERNAL_FAULT;
    external_fault_source = 0;
}

/* ========== 全局失能 ==========
 * 通过CAN命令统一关闭所有电机
 */
void Protection_SetGlobalDisable(void)
{
    prot_status |= PROT_GLOBAL_DISABLE;
}

/* ========== 全局使能 ==========
 * 通过CAN命令统一开启所有电机
 */
void Protection_SetGlobalEnable(void)
{
    prot_status &= ~PROT_GLOBAL_DISABLE;
}

/* ========== 是否全局失能 ========== */
uint8_t Protection_IsGlobalDisabled(void)
{
    return (prot_status & PROT_GLOBAL_DISABLE) ? 1 : 0;
}
