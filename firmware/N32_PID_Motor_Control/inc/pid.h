#ifndef __PID_H__
#define __PID_H__

#include "n32g45x.h"

/* PID控制器结构体
 * 位置式PID, 带积分抗饱和和输出限幅
 * 支持位置环和速度环双级联控制
 */
typedef struct
{
    float Kp;          /* 比例系数 */
    float Ki;          /* 积分系数 */
    float Kd;          /* 微分系数 */

    float target;      /* 目标值 */
    float actual;      /* 实际值 */

    float error;       /* 当前误差 */
    float error_last;  /* 上一次误差 */
    float error_prev;  /* 上上次误差 (用于不完全微分) */
    float error_integral; /* 积分累计 */

    float out;         /* 输出 */
    float out_max;     /* 输出上限 */
    float out_min;     /* 输出下限 */

    float integral_limit;  /* 积分限幅 */
    float dt;              /* 采样周期(秒) */
} PID_TypeDef;

/* 初始化PID控制器
 * pid: 控制器实例
 * kp, ki, kd: PID参数
 * out_min, out_max: 输出限幅
 * integral_limit: 积分限幅
 * dt: 采样周期(秒)
 */
void PID_Init(PID_TypeDef *pid, float kp, float ki, float kd,
              float out_min, float out_max, float integral_limit, float dt);

/* 计算PID输出（位置式）
 * pid: 控制器实例
 * target: 目标值
 * actual: 实际反馈值
 * 返回: PID输出 (已限幅)
 */
float PID_Calculate(PID_TypeDef *pid, float target, float actual);

/* 重置PID控制器（清除积分和历史误差） */
void PID_Reset(PID_TypeDef *pid);

#endif /* __PID_H__ */
