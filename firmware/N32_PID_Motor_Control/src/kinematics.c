#include "kinematics.h"
#include <math.h>
#include <stdio.h>

/* ========== 全局变量 ========== */
static Kinematics_TypeDef kin;
static int16_t current_wheel_rpm[4] = {0, 0, 0, 0};

/* ========== 圆周率 ========== */
#ifndef M_PI
#define M_PI   3.14159265358979323846f
#endif

/* ========== 初始化运动学参数 ========== */
void Kinematics_Init(float wheel_radius_mm,
                     float wheelbase_half_mm,
                     float track_half_mm,
                     float max_rpm)
{
    kin.wheel_radius = wheel_radius_mm / 1000.0f;     /* mm -> m */
    kin.L            = wheelbase_half_mm / 1000.0f;   /* mm -> m */
    kin.W            = track_half_mm / 1000.0f;       /* mm -> m */
    kin.L_plus_W     = kin.L + kin.W;                  /* L + W */
    kin.max_rpm      = max_rpm;

    /* 初始化轮速微调系数 */
    kin.wheel_trim[WHEEL_LF] = WHEEL_TRIM_LF;
    kin.wheel_trim[WHEEL_RF] = WHEEL_TRIM_RF;
    kin.wheel_trim[WHEEL_LR] = WHEEL_TRIM_LR;
    kin.wheel_trim[WHEEL_RR] = WHEEL_TRIM_RR;
}

/* ========== 轮子线速度 (mm/s) -> RPM ==========
 * v (m/s) = ω (rad/s) * r (m)
 * ω (rad/s) = RPM * 2π / 60
 * => RPM = v * 60 / (2π * r)
 *       = v_mm_s * 60 / (2π * r_mm)
 */
float Kinematics_SpeedToRPM(float speed_mm_s)
{
    float r_mm = kin.wheel_radius * 1000.0f;
    return speed_mm_s * 60.0f / (2.0f * M_PI * r_mm);
}

/* ========== RPM -> 轮子线速度 (mm/s) ========== */
float Kinematics_RPMToSpeed(float rpm)
{
    float r_mm = kin.wheel_radius * 1000.0f;
    return rpm * 2.0f * M_PI * r_mm / 60.0f;
}

/* ========== 设置轮子微调系数 ========== */
void Kinematics_SetWheelTrim(uint8_t wheel_idx, float trim)
{
    if (wheel_idx < 4)
    {
        kin.wheel_trim[wheel_idx] = trim;
    }
}

/* ========== 读取轮子微调系数 ========== */
float Kinematics_GetWheelTrim(uint8_t wheel_idx)
{
    if (wheel_idx < 4)
        return kin.wheel_trim[wheel_idx];
    return 1.0f;
}

/* ========== 麦克纳姆轮逆运动学 ==========
 * 底盘速度 -> 各轮速度
 *
 * 公式 (O型配置):
 *   v_LF = vx - vy - ω*(L+W)
 *   v_RF = vx + vy + ω*(L+W)
 *   v_LR = vx + vy - ω*(L+W)
 *   v_RR = vx - vy + ω*(L+W)
 *
 * 注意: 先算RPM, 再乘微调系数, 最后做饱和限幅
 */
uint8_t Kinematics_Inverse(float vx_mm_s, float vy_mm_s, float omega_mrad_s,
                           int16_t wheel_rpm[4])
{
    float v[4];        /* 各轮线速度 (mm/s) */
    float rpm[4];      /* 各轮转速 (RPM) */
    float omega_rad_s; /* rad/s */
    float v_rot;       /* 旋转线速度 (mm/s), ω*(L+W) */
    float max_rpm_f;
    float scale;
    uint8_t saturated = 0;
    int i;

    /* mrad/s -> rad/s */
    omega_rad_s = omega_mrad_s / 1000.0f;

    /* 旋转产生的线速度分量 (mm/s)
     * v_rot = ω * (L+W), 单位: rad/s * m = m/s, 转成 mm/s */
    v_rot = omega_rad_s * kin.L_plus_W * 1000.0f;

    /* 计算各轮线速度 (mm/s) */
    v[WHEEL_LF] = vx_mm_s - vy_mm_s - v_rot;
    v[WHEEL_RF] = vx_mm_s + vy_mm_s + v_rot;
    v[WHEEL_LR] = vx_mm_s + vy_mm_s - v_rot;
    v[WHEEL_RR] = vx_mm_s - vy_mm_s + v_rot;

    /* 线速度 -> RPM, 再乘微调系数 */
    for (i = 0; i < 4; i++)
        rpm[i] = Kinematics_SpeedToRPM(v[i]) * kin.wheel_trim[i];

    /* === 饱和限幅: 如果有轮子超过最大转速, 按比例压缩所有轮子 ===
     * 保证运动方向不变, 只是整体速度降低 */
    max_rpm_f = 0;
    for (i = 0; i < 4; i++)
    {
        float abs_rpm = (rpm[i] >= 0) ? rpm[i] : -rpm[i];
        if (abs_rpm > max_rpm_f)
            max_rpm_f = abs_rpm;
    }

    if (max_rpm_f > kin.max_rpm)
    {
        scale = kin.max_rpm / max_rpm_f;
        for (i = 0; i < 4; i++)
            rpm[i] *= scale;
        saturated = 1;
    }

    /* 输出 */
    for (i = 0; i < 4; i++)
    {
        wheel_rpm[i] = (int16_t)rpm[i];
        current_wheel_rpm[i] = wheel_rpm[i];
    }

    return saturated;
}

/* ========== 麦克纳姆轮正运动学 ==========
 * 各轮速度 -> 底盘速度 (用于里程计)
 *
 * 公式 (O型配置, 逆运算):
 *   vx = ( v1 + v2 + v3 + v4) / 4
 *   vy = (-v1 + v2 + v3 - v4) / 4
 *   ω  = (-v1 + v2 - v3 + v4) / (4*(L+W))
 *
 * 输入: wheel_rpm[4] - 4个轮子的实际RPM
 * 输出: vx, vy (mm/s), omega (mrad/s)
 *
 * 注意: 输入是实际RPM, 所以先除以微调系数还原成理论RPM,
 *       再转换成线速度做正运动学计算
 */
void Kinematics_Forward(const int16_t wheel_rpm[4],
                        float *vx_mm_s, float *vy_mm_s,
                        float *omega_mrad_s)
{
    float v[4];    /* 各轮线速度 (mm/s) */
    float vx, vy, omega;
    float inv_4LW; /* 1 / (4*(L+W)) */
    int i;

    /* RPM -> 线速度, 同时除以微调系数还原 */
    for (i = 0; i < 4; i++)
    {
        float rpm = (float)wheel_rpm[i];
        if (kin.wheel_trim[i] != 0)
            rpm /= kin.wheel_trim[i];
        v[i] = Kinematics_RPMToSpeed(rpm);
    }

    /* 正运动学公式 */
    vx = ( v[WHEEL_LF] + v[WHEEL_RF] + v[WHEEL_LR] + v[WHEEL_RR]) / 4.0f;
    vy = (-v[WHEEL_LF] + v[WHEEL_RF] + v[WHEEL_LR] - v[WHEEL_RR]) / 4.0f;

    /* ω = (-v1 + v2 - v3 + v4) / (4*(L+W))
     * 单位: mm/s / mm = rad/s  (因为L+W是米, 要先转成mm) */
    inv_4LW = 1.0f / (4.0f * kin.L_plus_W * 1000.0f);  /* 1/mm */
    omega = (-v[WHEEL_LF] + v[WHEEL_RF] - v[WHEEL_LR] + v[WHEEL_RR]) * inv_4LW;

    /* 输出 */
    if (vx_mm_s)    *vx_mm_s    = vx;
    if (vy_mm_s)    *vy_mm_s    = vy;
    if (omega_mrad_s) *omega_mrad_s = omega * 1000.0f;  /* rad/s -> mrad/s */
}

/* ========== 直接设置各轮速度 ========== */
void Kinematics_SetWheelSpeeds(const int16_t wheel_rpm[4])
{
    int i;
    for (i = 0; i < 4; i++)
        current_wheel_rpm[i] = wheel_rpm[i];
}

/* ========== 获取当前各轮目标速度 ========== */
void Kinematics_GetWheelSpeeds(int16_t wheel_rpm[4])
{
    int i;
    for (i = 0; i < 4; i++)
        wheel_rpm[i] = current_wheel_rpm[i];
}

/* ========== 打印运动学配置信息 ========== */
void Kinematics_PrintConfig(void)
{
    printf("\r\n===== Mecanum Kinematics Config =====\r\n");
    printf("  Wheel radius:   %.1f mm\r\n", kin.wheel_radius * 1000.0f);
    printf("  Wheelbase/2:    %.1f mm\r\n", kin.L * 1000.0f);
    printf("  Track width/2:  %.1f mm\r\n", kin.W * 1000.0f);
    printf("  L + W:          %.1f mm\r\n", kin.L_plus_W * 1000.0f);
    printf("  Max RPM:        %.0f\r\n", kin.max_rpm);
    printf("  Wheel trim:  LF=%.3f  RF=%.3f  LR=%.3f  RR=%.3f\r\n",
           kin.wheel_trim[0], kin.wheel_trim[1],
           kin.wheel_trim[2], kin.wheel_trim[3]);
    printf("=====================================\r\n");
}
