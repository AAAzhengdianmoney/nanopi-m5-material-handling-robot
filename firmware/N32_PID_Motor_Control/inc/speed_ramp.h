#ifndef __SPEED_RAMP_H__
#define __SPEED_RAMP_H__

#include "n32g45x.h"

/* ============================================================
 *  速度斜坡模块 (梯形加减速)
 * ============================================================
 *
 * 作用: 让电机速度平滑地加速/减速到目标值, 避免阶跃冲击
 *
 * 原理:
 *   每个控制周期, 当前速度向目标速度靠近 "加速量"
 *   - 加速时: current += accel_per_tick  (直到到达目标)
 *   - 减速时: current -= accel_per_tick  (直到到达目标)
 *
 * 用途:
 *   - 启动/停止时平滑过渡
 *   - 换向时先减速到0再反向加速
 *   - 减小机械冲击, 提高稳定性
 *
 * 使用:
 *   1. SpeedRamp_Init() 初始化
 *   2. SpeedRamp_SetTarget() 设置目标速度
 *   3. 每个PID周期调用 SpeedRamp_Step() 得到平滑后的速度
 * ============================================================ */

/* 速度斜坡结构体 */
typedef struct
{
    float   current_speed;   /* 当前速度 (RPM) */
    float   target_speed;    /* 目标速度 (RPM) */
    float   accel_rpm_per_s; /* 加速度 (RPM/秒) */
    float   decel_rpm_per_s; /* 减速度 (RPM/秒), 通常更大(急停) */
    float   dt;              /* 控制周期 (秒) */
} SpeedRamp_TypeDef;

/* 初始化速度斜坡
 *   ramp: 结构体指针
 *   accel_rpm_per_s: 加速度 (RPM/秒)
 *   decel_rpm_per_s: 减速度 (RPM/秒)
 *   dt_s: 调用周期 (秒)
 */
void SpeedRamp_Init(SpeedRamp_TypeDef *ramp,
                    float accel_rpm_per_s,
                    float decel_rpm_per_s,
                    float dt_s);

/* 设置目标速度 */
void SpeedRamp_SetTarget(SpeedRamp_TypeDef *ramp, float target_rpm);

/* 获取当前目标速度 */
float SpeedRamp_GetTarget(SpeedRamp_TypeDef *ramp);

/* 执行一步斜坡计算, 返回当前速度
 * 每个控制周期调用一次 */
float SpeedRamp_Step(SpeedRamp_TypeDef *ramp);

/* 获取当前速度 */
float SpeedRamp_GetCurrent(SpeedRamp_TypeDef *ramp);

/* 直接设置当前速度 (同时设置目标速度)
 * 用于从控板接收同步速度时, 直接覆盖本地斜坡 */
void SpeedRamp_SetCurrent(SpeedRamp_TypeDef *ramp, float speed_rpm);

/* 立即停止 (当前速度设为0, 目标也设为0) */
void SpeedRamp_Stop(SpeedRamp_TypeDef *ramp);

/* 立即到达目标 (跳过斜坡) */
void SpeedRamp_ForceTarget(SpeedRamp_TypeDef *ramp);

/* 是否已经到达目标
 * 返回: 1=已到达, 0=还在加减速中 */
uint8_t SpeedRamp_IsReached(SpeedRamp_TypeDef *ramp);

#endif /* __SPEED_RAMP_H__ */
