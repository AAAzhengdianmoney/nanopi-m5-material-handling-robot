#include "motor.h"
#include "clock_config.h"

/* ========== 内部状态缓存 ==========
 * 避免每10ms重复设置相同的频率/方向, 减少TIM4重启次数
 */
static int16_t  current_speed_rpm = 0;    /* 当前设定速度 (RPM), 0=停止 */
static uint8_t  motor_running   = 0;      /* 电机是否运行中 (1=运行, 0=停止) */

/* ========== 电机初始化 ========== */
void Motor_Init(void)
{
    GPIO_InitType GPIO_InitStructure;
    TIM_TimeBaseInitType TIM_TimeBaseStruct;
    NVIC_InitType NVIC_InitStructure;
    uint32_t timer_freq;
    uint16_t prescaler;

    /* 启用时钟 */
    RCC_EnableAPB2PeriphClk(MOTOR_STEP_GPIO_CLK | MOTOR_DIR_GPIO_CLK
                            | MOTOR_SPREAD_GPIO_CLK | MOTOR_DIAG_GPIO_CLK
                            | RCC_APB2_PERIPH_AFIO, ENABLE);
    RCC_EnableAPB1PeriphClk(MOTOR_STEP_TIM_CLK, ENABLE);

    /* STEP (PA4) 和 DIR (PA3) - 推挽输出 */
    GPIO_InitStruct(&GPIO_InitStructure);
    GPIO_InitStructure.GPIO_Mode  = GPIO_Mode_Out_PP;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_InitStructure.Pin        = MOTOR_STEP_PIN | MOTOR_DIR_PIN;
    GPIO_InitPeripheral(MOTOR_STEP_GPIO, &GPIO_InitStructure);

    /* SPREAD (PB1) - 推挽输出, 默认LOW=StealthChop */
    GPIO_InitStructure.Pin = MOTOR_SPREAD_PIN;
    GPIO_InitPeripheral(MOTOR_SPREAD_GPIO, &GPIO_InitStructure);
    MOTOR_SPREAD_GPIO->PBC = MOTOR_SPREAD_PIN;  /* LOW = StealthChop */

    /* DIAG (PB8) - 上拉输入 (TMC2209 DIAG开漏输出)
     * DIAG是开漏输出, 低电平有效:
     *   正常: DIAG高阻 -> 内部上拉 -> 高电平
     *   错误: DIAG导通到GND -> 低电平
     * 没有外部上拉电阻, 用MCU内部上拉替代 */
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IPU;
    GPIO_InitStructure.Pin       = MOTOR_DIAG_PIN;
    GPIO_InitPeripheral(MOTOR_DIAG_GPIO, &GPIO_InitStructure);

    /* 初始状态: STEP=LOW, DIR=HIGH(CW) */
    MOTOR_STEP_GPIO->PBC = MOTOR_STEP_PIN;
    MOTOR_DIR_GPIO->PBSC = MOTOR_DIR_PIN;   /* HIGH = CW正转 */

    /* TIM4: 用于STEP脉冲生成, 1us tick */
    timer_freq = Clock_GetAPB1TimerFreq();
    prescaler = (uint16_t)(timer_freq / 1000000 - 1);

    TIM_InitTimBaseStruct(&TIM_TimeBaseStruct);
    TIM_TimeBaseStruct.Prescaler = prescaler;
    TIM_TimeBaseStruct.CntMode   = TIM_CNT_MODE_UP;
    TIM_TimeBaseStruct.Period    = 0xFFFF;  /* 初始最大值, 后续动态修改 */
    TIM_TimeBaseStruct.ClkDiv    = TIM_CLK_DIV1;
    TIM_TimeBaseStruct.RepetCnt  = 0;
    TIM_InitTimeBase(MOTOR_STEP_TIM, &TIM_TimeBaseStruct);

    /* ARPE必须DISABLE: 动态修改ARR时立即生效
     * 如果ARPE=ENABLE, 写入ARR的是影子寄存器, 实际ARR只在溢出时才更新 */
    TIM_ConfigArPreload(MOTOR_STEP_TIM, DISABLE);
    TIM_ConfigInt(MOTOR_STEP_TIM, TIM_INT_UPDATE, ENABLE);

    /* TIM4: 最高优先级(0), STEP脉冲不能被延迟 */
    NVIC_InitStructure.NVIC_IRQChannel                   = TIM4_IRQn;
    NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority  = 0;
    NVIC_InitStructure.NVIC_IRQChannelSubPriority         = 0;
    NVIC_InitStructure.NVIC_IRQChannelCmd                 = ENABLE;
    NVIC_Init(&NVIC_InitStructure);

    /* 初始状态: 停止 */
    motor_running     = 0;
    current_speed_rpm = 0;
}

/* ========== 设置STEP频率 (完整重启TIM4) ==========
 * 用于从停止状态启动，或方向改变后重新启动
 *
 * 注意: 此函数可能在中断中调用, 禁止使用printf等阻塞函数
 */
static void Motor_StartStepFreq(uint32_t freq)
{
    uint16_t period;

    /* 限幅 */
    if (freq < MOTOR_MIN_STEP_FREQ)
        freq = MOTOR_MIN_STEP_FREQ;
    if (freq > MOTOR_MAX_STEP_FREQ)
        freq = MOTOR_MAX_STEP_FREQ;

    /* 定时器tick = 1us, 2*freq次翻转每秒
     * period = 1000000 / (2 * freq) */
    period = (uint16_t)(1000000 / (2 * freq));
    if (period < 2)
        period = 2;

    /* 停止定时器, 确保STEP=LOW, 设置ARR, 清零计数, 启动
     * 保证第一个上升沿是完整的STEP脉冲 */
    TIM_Enable(MOTOR_STEP_TIM, DISABLE);
    MOTOR_STEP_GPIO->PBC = MOTOR_STEP_PIN;   /* STEP = LOW */
    TIM_SetAutoReload(MOTOR_STEP_TIM, period - 1);
    TIM_ClrIntPendingBit(MOTOR_STEP_TIM, TIM_INT_UPDATE);
    TIM_SetCnt(MOTOR_STEP_TIM, 0);
    TIM_Enable(MOTOR_STEP_TIM, ENABLE);

    motor_running = 1;
}

/* ========== 设置方向 ==========
 * DIR HIGH = CW正转, DIR LOW = CCW反转
 * 注意: DIR需要在STEP上升沿前至少20ns稳定 (TMC2209 datasheet)
 */
void Motor_SetDirection(MotorDir_TypeDef dir)
{
    if (dir == MOTOR_DIR_CW)
        MOTOR_DIR_GPIO->PBSC = MOTOR_DIR_PIN;   /* DIR HIGH = CW正转 */
    else
        MOTOR_DIR_GPIO->PBC  = MOTOR_DIR_PIN;   /* DIR LOW = CCW反转 */
}

/* ========== 设置速度(RPM) ==========
 * 优化:
 *   - 速度相同且方向相同 -> 直接返回, 不操作TIM4
 *   - 同方向调速       -> 只改ARR, 不重启TIM4
 *   - 方向改变或从停止启动 -> 完整重启TIM4
 */
void Motor_SetSpeed(int16_t speed_rpm)
{
    uint32_t freq;
    int16_t abs_speed;
    uint16_t period;
    uint8_t same_dir;

    if (speed_rpm == 0)
    {
        Motor_Stop();
        return;
    }

    /* 速度完全相同 -> 直接返回 */
    if (speed_rpm == current_speed_rpm && motor_running)
        return;

    /* 判断方向是否相同 */
    same_dir = ((speed_rpm > 0 && current_speed_rpm > 0) ||
                (speed_rpm < 0 && current_speed_rpm < 0)) ? 1 : 0;

    /* 计算STEP频率: freq = RPM * steps_per_rev / 60 */
    abs_speed = (speed_rpm >= 0) ? speed_rpm : -speed_rpm;
    freq = (uint32_t)abs_speed * MOTOR_STEPS_PER_REV / 60;

    /* 限幅 */
    if (freq < MOTOR_MIN_STEP_FREQ)
        freq = MOTOR_MIN_STEP_FREQ;
    if (freq > MOTOR_MAX_STEP_FREQ)
        freq = MOTOR_MAX_STEP_FREQ;

    period = (uint16_t)(1000000 / (2 * freq));
    if (period < 2)
        period = 2;

    if (motor_running && same_dir)
    {
        /* 同方向运行中, 只是速度变化 -> 直接改ARR
         * ARPE=DISABLE, 写入立即生效
         * 注意: 如果新ARR < 当前CNT, 定时器会计到0xFFFF才溢出,
         *       最多延迟1个周期, 可接受 */
        TIM_SetAutoReload(MOTOR_STEP_TIM, period - 1);
    }
    else
    {
        /* 停止状态 或 方向改变 -> 需要完整重启
         * 先设置方向, 再启动定时器 (确保DIR建立时间) */
        Motor_SetDirection((speed_rpm > 0) ? MOTOR_DIR_CW : MOTOR_DIR_CCW);
        Motor_StartStepFreq(freq);
    }

    current_speed_rpm = speed_rpm;
}

/* ========== 停止电机 ========== */
void Motor_Stop(void)
{
    TIM_Enable(MOTOR_STEP_TIM, DISABLE);
    MOTOR_STEP_GPIO->PBC = MOTOR_STEP_PIN;   /* STEP = LOW */
    motor_running     = 0;
    current_speed_rpm = 0;
}

/* ========== 设置斩波模式 ==========
 * StealthChop: 静音, 低动态
 * SpreadCycle: 高动态, 有轻微噪音
 */
void Motor_SetChopMode(MotorChopMode_TypeDef mode)
{
    if (mode == MOTOR_CHOP_STEALTHCHOP)
        MOTOR_SPREAD_GPIO->PBC = MOTOR_SPREAD_PIN;  /* LOW */
    else
        MOTOR_SPREAD_GPIO->PBSC = MOTOR_SPREAD_PIN;  /* HIGH */
}

/* ========== 读取DIAG引脚 ==========
 * 返回: 1 = 有错误 (DIAG低电平 = 开漏导通 = 过温/短路/开路)
 *       0 = 正常  (DIAG高电平 = 高阻 + 内部上拉)
 *
 * TMC2209 DIAG是开漏输出, 低电平有效:
 *   - 正常: 高阻态, 内部上拉拉高 = 高电平
 *   - 错误: 导通到GND = 低电平
 * 硬件没有外部上拉电阻, 使用MCU内部上拉 (GPIO_Mode_IPU)
 */
uint8_t Motor_ReadDiag(void)
{
    /* DIAG低电平 = 错误, 所以返回时取反 */
    return (MOTOR_DIAG_GPIO->PID & MOTOR_DIAG_PIN) ? 0 : 1;
}

/* ========== 读取电机运行状态 ========== */
uint8_t Motor_IsRunning(void)
{
    return motor_running;
}

/* ========== 获取当前设定速度 ========== */
int16_t Motor_GetSetSpeed(void)
{
    return current_speed_rpm;
}
