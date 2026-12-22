#include "speed_ramp.h"
#include <math.h>

/* 到达判定阈值 (RPM) */
#define RAMP_REACHED_THRESHOLD   0.5f

/* ========== 初始化速度斜坡 ========== */
void SpeedRamp_Init(SpeedRamp_TypeDef *ramp,
                    float accel_rpm_per_s,
                    float decel_rpm_per_s,
                    float dt_s)
{
    ramp->current_speed   = 0.0f;
    ramp->target_speed    = 0.0f;
    ramp->accel_rpm_per_s = accel_rpm_per_s;
    ramp->decel_rpm_per_s = decel_rpm_per_s;
    ramp->dt              = dt_s;
}

/* ========== 设置目标速度 ========== */
void SpeedRamp_SetTarget(SpeedRamp_TypeDef *ramp, float target_rpm)
{
    ramp->target_speed = target_rpm;
}

/* ========== 获取目标速度 ========== */
float SpeedRamp_GetTarget(SpeedRamp_TypeDef *ramp)
{
    return ramp->target_speed;
}

/* ========== 执行一步斜坡 ==========
 * 每个控制周期调用一次
 * 返回平滑后的当前速度
 */
float SpeedRamp_Step(SpeedRamp_TypeDef *ramp)
{
    float diff;         /* 目标与当前的差值 */
    float step;         /* 本步变化量 */
    float abs_diff;
    float ramp_rate;    /* 本步使用的斜率 (加速或减速) */

    diff = ramp->target_speed - ramp->current_speed;

    /* 已经到达目标附近 */
    abs_diff = (diff >= 0) ? diff : -diff;
    if (abs_diff < RAMP_REACHED_THRESHOLD)
    {
        ramp->current_speed = ramp->target_speed;
        return ramp->current_speed;
    }

    /* 判断是加速还是减速
     * 加速: 速度绝对值在增大 (向非零方向走)
     * 减速: 速度绝对值在减小 (向0靠近)
     * 简单判断: 朝向0走 = 减速, 远离0走 = 加速
     * 其实更准确的是看速度变化方向...
     * 这里用统一的方法: 看 diff 的符号和 current_speed 的符号关系
     *
     * 简化处理: 统一用 accel 加速, 用 decel 减速(向0靠近时)
     * 但其实换向时也是先减速再反向加速, 所以:
     *   - 当 target 和 current 同号, 且 |target| > |current|: 加速
     *   - 其他情况: 减速
     *
     * 为了简单可靠, 直接:
     *   如果 |current| < |target| 且 current 和 target 同号 -> 加速
     *   否则 -> 减速
     */

    {
        float abs_current = (ramp->current_speed >= 0) ?
                            ramp->current_speed : -ramp->current_speed;
        float abs_target  = (ramp->target_speed >= 0) ?
                            ramp->target_speed : -ramp->target_speed;
        uint8_t same_sign;

        same_sign = ((ramp->current_speed >= 0 && ramp->target_speed >= 0) ||
                     (ramp->current_speed <  0 && ramp->target_speed <  0)) ? 1 : 0;

        if (same_sign && abs_target > abs_current)
        {
            /* 加速过程: 速度大小在增加 */
            ramp_rate = ramp->accel_rpm_per_s;
        }
        else
        {
            /* 减速过程: 包括刹车、换向减速阶段 */
            ramp_rate = ramp->decel_rpm_per_s;
        }
    }

    /* 本步最大变化量 = 加速度 * 周期 */
    step = ramp_rate * ramp->dt;

    /* 限制变化量不超过差值 */
    if (step > abs_diff)
        step = abs_diff;

    /* 向目标方向移动 */
    if (diff > 0)
        ramp->current_speed += step;
    else
        ramp->current_speed -= step;

    return ramp->current_speed;
}

/* ========== 获取当前速度 ========== */
float SpeedRamp_GetCurrent(SpeedRamp_TypeDef *ramp)
{
    return ramp->current_speed;
}

/* ========== 直接设置当前速度 ==========
 * 同时设置当前速度和目标速度
 * 用于从控板接收同步速度时, 直接覆盖本地斜坡
 */
void SpeedRamp_SetCurrent(SpeedRamp_TypeDef *ramp, float speed_rpm)
{
    ramp->current_speed = speed_rpm;
    ramp->target_speed  = speed_rpm;
}

/* ========== 立即停止 ========== */
void SpeedRamp_Stop(SpeedRamp_TypeDef *ramp)
{
    ramp->current_speed = 0.0f;
    ramp->target_speed  = 0.0f;
}

/* ========== 强制到达目标 ========== */
void SpeedRamp_ForceTarget(SpeedRamp_TypeDef *ramp)
{
    ramp->current_speed = ramp->target_speed;
}

/* ========== 是否到达目标 ========== */
uint8_t SpeedRamp_IsReached(SpeedRamp_TypeDef *ramp)
{
    float diff = ramp->target_speed - ramp->current_speed;
    float abs_diff = (diff >= 0) ? diff : -diff;
    return (abs_diff < RAMP_REACHED_THRESHOLD) ? 1 : 0;
}
