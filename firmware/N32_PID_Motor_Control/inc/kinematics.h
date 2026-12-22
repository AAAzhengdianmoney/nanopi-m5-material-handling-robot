#ifndef __KINEMATICS_H__
#define __KINEMATICS_H__

#include "n32g45x.h"

/* ============================================================
 *  麦克纳姆轮 (Mecanum Wheel) 运动学模块
 * ============================================================
 *
 * 轮子布局 (O型配置, 俯视图):
 *
 *         前
 *    1 \       / 2     1=左前LF, 2=右前RF
 *       \     /
 *       /     \
 *    3 /       \ 4    3=左后LR, 4=右后RR
 *         后
 *
 * 滚轮方向: 呈"O"形, 前后端向内倾斜45度
 *
 * 逆运动学 (底盘速度 -> 各轮速度):
 *   v_LF = vx - vy - ω*(L+W)
 *   v_RF = vx + vy + ω*(L+W)
 *   v_LR = vx + vy - ω*(L+W)
 *   v_RR = vx - vy + ω*(L+W)
 *
 * 正运动学 (各轮速度 -> 底盘速度):
 *   vx = ( v_LF + v_RF + v_LR + v_RR) / 4
 *   vy = (-v_LF + v_RF + v_LR - v_RR) / 4
 *   ω  = (-v_LF + v_RF - v_LR + v_RR) / (4*(L+W))
 *
 * 其中:
 *   vx = 前后线速度 (mm/s), 正=前进
 *   vy = 左右线速度 (mm/s), 正=向左
 *   ω  = 角速度   (mrad/s), 正=逆时针(左转)
 *   L  = 轴距的一半 (mm), 即前后轮中心距 / 2
 *   W  = 轮距的一半 (mm), 即左右轮中心距 / 2
 * ============================================================ */

/* ========== 物理参数 (根据实际小车修改) ========== */
#ifndef WHEEL_RADIUS_MM
#define WHEEL_RADIUS_MM       40.0f   /* 轮子半径, mm */
#endif

#ifndef WHEELBASE_HALF_MM
#define WHEELBASE_HALF_MM    100.0f   /* 轴距的一半 (前后轮中心距/2), mm */
#endif

#ifndef TRACK_WIDTH_HALF_MM
#define TRACK_WIDTH_HALF_MM  100.0f   /* 轮距的一半 (左右轮中心距/2), mm */
#endif

/* ========== 轮速微调系数 ==========
 * 用于补偿4个轮子的机械差异 (直径/摩擦力不一致等)
 * 默认1.0, 实际值根据调试修改
 *   - >1.0: 该轮加速 (比如轮子直径偏小)
 *   - <1.0: 该轮减速 (比如轮子直径偏大)
 *
 * 也可以通过CAN命令在线调整
 */
#define WHEEL_TRIM_LF        1.00f
#define WHEEL_TRIM_RF        1.00f
#define WHEEL_TRIM_LR        1.00f
#define WHEEL_TRIM_RR        1.00f

/* 轮子编号 */
#define WHEEL_LF              0   /* 左前 */
#define WHEEL_RF              1   /* 右前 */
#define WHEEL_LR              2   /* 左后 */
#define WHEEL_RR              3   /* 右后 */

/* ========== 运动学结构体 ========== */
typedef struct
{
    float wheel_radius;     /* 轮子半径, m */
    float L;                /* 轴距一半, m */
    float W;                /* 轮距一半, m */
    float L_plus_W;         /* L + W (旋转半径因子), m */
    float max_rpm;          /* 电机最大转速, RPM */
    float wheel_trim[4];    /* 各轮微调系数 [LF,RF,LR,RR] */
} Kinematics_TypeDef;

/* ========== 函数声明 ========== */

/* 初始化运动学参数 */
void Kinematics_Init(float wheel_radius_mm,
                     float wheelbase_half_mm,
                     float track_half_mm,
                     float max_rpm);

/* 麦克纳姆轮逆运动学 (底盘速度 -> 各轮速度)
 *   vx_mm_s:    前后线速度 (mm/s), 正=前进
 *   vy_mm_s:    左右线速度 (mm/s), 正=向左
 *   omega_mrad_s: 角速度 (mrad/s), 正=逆时针
 *   wheel_rpm:  输出数组, 4个轮子的目标RPM [LF, RF, LR, RR]
 * 返回: 0=正常, 1=已饱和限幅
 */
uint8_t Kinematics_Inverse(float vx_mm_s, float vy_mm_s, float omega_mrad_s,
                           int16_t wheel_rpm[4]);

/* 麦克纳姆轮正运动学 (各轮速度 -> 底盘速度)
 *   wheel_rpm:  4个轮子的实际RPM [LF, RF, LR, RR]
 *   vx_mm_s:    输出 - 前后线速度 (mm/s)
 *   vy_mm_s:    输出 - 左右线速度 (mm/s)
 *   omega_mrad_s: 输出 - 角速度 (mrad/s)
 */
void Kinematics_Forward(const int16_t wheel_rpm[4],
                        float *vx_mm_s, float *vy_mm_s,
                        float *omega_mrad_s);

/* 设置单个轮子的微调系数
 *   wheel_idx: 轮子编号 (WHEEL_LF~WHEEL_RR)
 *   trim: 微调系数 (1.0=正常, >1=加速, <1=减速)
 */
void Kinematics_SetWheelTrim(uint8_t wheel_idx, float trim);

/* 读取轮子微调系数 */
float Kinematics_GetWheelTrim(uint8_t wheel_idx);

/* 直接设置各轮速度 (调试用) */
void Kinematics_SetWheelSpeeds(const int16_t wheel_rpm[4]);

/* 获取当前计算的各轮目标速度 */
void Kinematics_GetWheelSpeeds(int16_t wheel_rpm[4]);

/* 轮子线速度 (mm/s) -> RPM */
float Kinematics_SpeedToRPM(float speed_mm_s);

/* RPM -> 轮子线速度 (mm/s) */
float Kinematics_RPMToSpeed(float rpm);

/* 打印运动学配置信息 (串口) */
void Kinematics_PrintConfig(void);

#endif /* __KINEMATICS_H__ */
