#include "pid.h"

/* ========== PID初始化 ========== */
void PID_Init(PID_TypeDef *pid, float kp, float ki, float kd,
              float out_min, float out_max, float integral_limit, float dt)
{
    pid->Kp = kp;
    pid->Ki = ki;
    pid->Kd = kd;
    pid->out_min = out_min;
    pid->out_max = out_max;
    pid->integral_limit = integral_limit;
    pid->dt = dt;

    PID_Reset(pid);
}

/* ========== PID计算（位置式） ==========
 * 标准位置式PID:
 *   out = Kp*error + Ki*∫error*dt + Kd*(d_error/dt)
 *
 * 改进:
 *   - 积分抗饱和(遇限削弱积分法)
 *   - 微分先行(对误差微分, 避免目标阶跃冲击)
 *   - 输出限幅
 */
float PID_Calculate(PID_TypeDef *pid, float target, float actual)
{
    float derivative;
    float integral_increment;

    pid->target = target;
    pid->actual = actual;
    pid->error  = target - actual;

    /* --- 积分项 (带遇限削弱抗饱和) --- */
    integral_increment = pid->Ki * pid->error * pid->dt;

    /* 仅当输出未饱和时积分累加; 饱和时仅在误差方向相反时累加(反向消除饱和) */
    if ((pid->out < pid->out_max && pid->out > pid->out_min) ||
        (pid->out >= pid->out_max && pid->error < 0) ||
        (pid->out <= pid->out_min && pid->error > 0))
    {
        pid->error_integral += integral_increment;

        /* 积分限幅 */
        if (pid->error_integral > pid->integral_limit)
            pid->error_integral = pid->integral_limit;
        else if (pid->error_integral < -pid->integral_limit)
            pid->error_integral = -pid->integral_limit;
    }

    /* --- 微分项 (对误差微分) ---
     * derivative = (error - error_last) / dt */
    derivative = (pid->error - pid->error_last) / pid->dt;

    /* --- PID输出 --- */
    pid->out = pid->Kp * pid->error
             + pid->error_integral
             + pid->Kd * derivative;

    /* --- 输出限幅 --- */
    if (pid->out > pid->out_max)
        pid->out = pid->out_max;
    else if (pid->out < pid->out_min)
        pid->out = pid->out_min;

    /* --- 更新历史误差 --- */
    pid->error_prev = pid->error_last;
    pid->error_last = pid->error;

    return pid->out;
}

/* ========== PID复位 ========== */
void PID_Reset(PID_TypeDef *pid)
{
    pid->target         = 0.0f;
    pid->actual         = 0.0f;
    pid->error          = 0.0f;
    pid->error_last     = 0.0f;
    pid->error_prev     = 0.0f;
    pid->error_integral = 0.0f;
    pid->out            = 0.0f;
}
