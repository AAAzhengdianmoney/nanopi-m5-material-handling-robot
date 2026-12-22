#ifndef __MAIN_H__
#define __MAIN_H__

#include "n32g45x.h"
#include "pid.h"
#include "motor.h"
#include "encoder.h"
#include "can_comm.h"
#include "kinematics.h"
#include "speed_ramp.h"
#include "bsp.h"
#include "protection.h"

/* ========== 麦克纳姆轮底盘物理参数 ==========
 * 根据你的实际小车修改这些值!
 */
#define CHASSIS_WHEEL_RADIUS_MM     40.0f   /* 轮子半径 (mm) */
#define CHASSIS_WHEELBASE_HALF_MM  100.0f   /* 轴距一半 - 前后轮中心距/2 (mm) */
#define CHASSIS_TRACK_HALF_MM      100.0f   /* 轮距一半 - 左右轮中心距/2 (mm) */

/* ========== 速度斜坡参数 ========== */
#define RAMP_ACCEL_RPM_PER_S       1000.0f   /* 加速度 (RPM/秒) - 越大越快 */
#define RAMP_DECEL_RPM_PER_S       1500.0f   /* 减速度 (RPM/秒) - 通常比加速大 */

/* ========== 定时器定义 ========== */
#define PID_TIMER_TIM        TIM2
#define PID_TIMER_CLK        RCC_APB1_PERIPH_TIM2
#define PID_PERIOD_MS        10           /* PID控制周期 10ms = 100Hz */
#define PID_PERIOD_S         0.01f        /* 秒 */

/* ========== CAN发送分频 ========== */
#define CAN_TX_DIVIDER       10          /* 每10次PID循环发一次CAN = 10Hz (10*10ms=100ms) */

/* ========== 控制模式 ========== */
typedef enum
{
    CTRL_MODE_SPEED = 0,    /* 速度环模式 */
    CTRL_MODE_POSITION = 1  /* 位置环模式 */
} CtrlMode_TypeDef;

/* ========== PID参数 - 速度环 ==========
 * 速度环输入=RPM误差, 输出=RPM命令
 * 调节顺序: 先调Kp -> 再加Ki -> 最后加Kd
 */
#define SPEED_PID_KP               1.0f
#define SPEED_PID_KI               0.15f
#define SPEED_PID_KD               0.02f
#define SPEED_PID_INTEGRAL_LIMIT   500.0f

/* ========== PID参数 - 位置环 ==========
 * 位置环输入=位置误差(编码器计数), 输出=目标速度(RPM)
 * Ki通常为0 (靠速度环的积分消除静差)
 */
#define POS_PID_KP                 0.15f    /* 比例 (RPM / 编码器计数) */
#define POS_PID_KI                 0.0f     /* 位置环通常不用积分 */
#define POS_PID_KD                 0.08f
#define POS_PID_INTEGRAL_LIMIT     50.0f

/* ========== 全局变量 ========== */
/* PID控制器 */
extern PID_TypeDef speed_pid;     /* 速度环 */
extern PID_TypeDef pos_pid;       /* 位置环 */

/* 速度斜坡 */
extern SpeedRamp_TypeDef speed_ramp;

/* 状态变量 */
extern volatile uint8_t  pid_update_flag;
extern volatile int16_t  current_rpm;
extern volatile int32_t  current_position;  /* 当前位置(编码器计数) */
extern volatile int16_t  target_rpm;       /* 目标速度 (斜坡前) */
extern volatile int32_t  target_position;  /* 目标位置(编码器计数) */
extern volatile int16_t  pid_output;

/* 控制模式 */
extern volatile CtrlMode_TypeDef ctrl_mode;

/* 保护状态 */
extern volatile uint8_t  prot_status;

/* ========== 主控模式 ==========
 * 1号板(ID=1)默认为主控板:
 *   - 接收 0x300 底盘运动命令
 *   - 做麦克纳姆轮逆运动学解算
 *   - 做4路全局同步斜坡
 *   - 通过 0x310 广播4轮同步速度
 *
 * 2~4号板为从控板:
 *   - 接收 0x310 同步速度
 *   - 直接用收到的速度作为PID目标, 跳过本地斜坡
 *
 * 可以通过CAN命令切换模式, 但默认1号板为主控
 */
#define BOARD_ID_MASTER         1   /* 主控板ID */

/* 串口控制模式标志 - 串口命令时跳过H750心跳检测 */
extern volatile uint8_t serial_control_active;

/* 开环模式标志 - 绕过PID和保护直接控制电机 (调试用) */
extern volatile uint8_t open_loop_mode;

/* 调试: TIM4中断计数 (STEP脉冲生成) */
extern volatile uint32_t tim4_isr_count;

/* ========== H750上位机心跳超时 ==========
 * 主控板(1号板)如果超过此时间没收到0x300底盘命令
 * 自动停车, 防止H750死机后小车失控
 *
 * 单位: PID周期数 (1周期=10ms)
 *   50 = 500ms
 *   100 = 1s
 *
 * 串口调试时自动跳过此检测 (serial_control_active=1)
 */
#define H750_HEARTBEAT_TIMEOUT    100  /* 100*10ms = 1秒无命令超时 */

/* ========== 函数声明 ========== */
void PID_TIMER_Init(void);

#endif /* __MAIN_H__ */
