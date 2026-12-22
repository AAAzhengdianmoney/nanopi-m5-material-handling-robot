#ifndef __PROTECTION_H__
#define __PROTECTION_H__

#include "n32g45x.h"

/* ============================================================
 *  电机保护模块
 * ============================================================
 *
 * 检测以下故障并执行保护动作:
 *   1. 堵转保护 (Stall)
 *      - 条件: 目标速度 > 阈值, 但实际速度 < 阈值, 持续一定时间
 *      - 动作: 停止电机输出
 *
 *   2. 超速保护 (Overspeed)
 *      - 条件: 实际速度超过最大允许值, 持续一定时间
 *      - 动作: 停止电机输出
 *
 *   3. TMC2209 DIAG错误
 *      - 条件: DIAG引脚持续有效 (过温/短路/开路)
 *      - 动作: 停止电机输出
 *
 *   4. 编码器通信故障
 *      - 条件: 编码器SPI通信连续失败超过阈值
 *      - 动作: 停止电机输出 (反馈不可靠时不能继续闭环)
 *
 *   5. 软件限位保护 (Position Limit)
 *      - 条件: 当前位置超过设定的最大/最小位置
 *      - 动作: 停止电机, 禁止向超限方向继续运动
 *      - 注意: 可以向反方向运动退出限位
 *
 *   6. 运动超时保护 (Motion Timeout)
 *      - 条件: 位置模式下, 超过设定时间仍未到达目标位置
 *      - 动作: 停止电机, 触发超时保护
 *      - 防止丢步/堵转导致永远到不了目标
 *
 * 保护动作: 立即停止电机输出 (停止STEP脉冲) + 复位PID
 * 清除保护: 故障排除后通过 Protection_Clear() 手动清除
 *
 * 注意: 软件限位比较特殊 - 触发后可以反向运动退出限位,
 *       不需要调用 Protection_Clear().
 * ============================================================ */

/* 保护状态标志位 */
#define PROT_NONE          0x00
#define PROT_STALL         0x01  /* 堵转 */
#define PROT_OVERSPEED     0x02  /* 超速 */
#define PROT_TMC_DIAG      0x04  /* TMC2209 DIAG错误 */
#define PROT_ENCODER_ERR   0x08  /* 编码器通信故障 */
#define PROT_POS_LIMIT     0x10  /* 软件限位 */
#define PROT_MOTION_TIMEOUT 0x20 /* 运动超时 */
#define PROT_EXTERNAL_FAULT 0x40 /* 外部故障 (其他板子广播的故障) */
#define PROT_GLOBAL_DISABLE 0x80 /* 全局失能 (CAN命令关闭所有电机) */

/* ========== 堵转保护参数 ========== */
#define PROT_STALL_SPEED_THRESHOLD   5      /* 堵转速度阈值 (RPM) */
#define PROT_STALL_TIME_MS           500    /* 堵转持续时间 (ms) */

/* ========== 超速保护参数 ========== */
#define PROT_OVERSPEED_THRESHOLD     400    /* 超速阈值 (RPM) */
#define PROT_OVERSPEED_TIME_MS       200    /* 超速持续时间 (ms) */

/* ========== DIAG错误保护参数 ========== */
#define PROT_DIAG_TIME_MS            50     /* DIAG持续时间 (ms), 防抖 */

/* ========== 编码器故障保护参数 ========== */
#define PROT_ENCODER_ERR_THRESHOLD   10     /* 连续错误次数阈值 */

/* ========== 软件限位保护参数 ==========
 * 默认值: 不启用 (min > max 表示禁用)
 * 可以通过 Protection_SetPositionLimit() 动态设置
 */
#define PROT_POS_LIMIT_MIN_DEFAULT    0      /* 位置下限 (编码器计数) */
#define PROT_POS_LIMIT_MAX_DEFAULT   -1      /* 位置上限 (编码器计数) */

/* ========== 运动超时保护参数 ==========
 * 默认值: 0 = 禁用
 * 可以通过 Protection_SetMotionTimeout() 动态设置
 * 只在位置模式下有效
 */
#define PROT_MOTION_TIMEOUT_MS_DEFAULT   0   /* 运动超时时间 (ms), 0=禁用 */

/* 到达判定阈值 (编码器计数)
 * 当前位置与目标位置差小于此值, 认为已到达 */
#define PROT_POS_REACHED_THRESHOLD    20

/* 保护检查周期 (ms) - 与PID周期一致 */
#define PROT_CHECK_PERIOD_MS         10

/* ========== 函数声明 ========== */
void    Protection_Init(void);

/* 保护检查 (在每个PID周期调用)
 *   target_rpm: 目标转速
 *   actual_rpm: 实际转速
 *   diag_pin:   TMC2209 DIAG错误标志 (1=错误, 0=正常)
 *   encoder_err: 编码器是否有错误 (1=错误, 0=正常)
 *   position:   当前位置 (编码器计数)
 *   ctrl_mode:  控制模式 (0=速度, 1=位置)
 *   target_pos: 目标位置 (位置模式时用)
 * 返回: 当前保护状态
 */
uint8_t Protection_Check(int16_t target_rpm, int16_t actual_rpm,
                         uint8_t diag_pin, uint8_t encoder_err,
                         int32_t position, uint8_t ctrl_mode,
                         int32_t target_pos);

uint8_t Protection_GetStatus(void);
void    Protection_Clear(void);
uint8_t Protection_IsActive(void);

/* ========== 软件限位 ==========
 * 设置位置上下限 (编码器计数)
 * min > max 表示禁用限位
 */
void    Protection_SetPositionLimit(int32_t min, int32_t max);
void    Protection_GetPositionLimit(int32_t *min, int32_t *max);

/* 查询是否在限位状态, 以及是哪个方向
 * 返回: 0=正常, 1=正向限位(已到最大值), -1=负向限位(已到最小值)
 */
int8_t  Protection_GetLimitDirection(void);

/* ========== 运动超时 ==========
 * 设置超时时间 (ms), 0=禁用
 * 位置模式下, 超过此时间未到达目标则触发超时保护
 */
void    Protection_SetMotionTimeout(uint16_t timeout_ms);
uint16_t Protection_GetMotionTimeout(void);

/* 重置超时计时器 (收到新的目标位置时应该调用) */
void    Protection_ResetMotionTimer(void);

/* ========== 外部故障 ==========
 * 其他板子通过CAN广播故障过来, 本板也要停机
 * source: 故障源节点ID (1~4)
 */
void    Protection_SetExternalFault(uint8_t source);
uint8_t Protection_GetExternalFaultSource(void);
void    Protection_ClearExternalFault(void);

/* ========== 全局使能/失能 ==========
 * 通过CAN命令统一控制所有电机的使能状态
 * 失能状态下, 电机停止输出, PID不运行
 */
void    Protection_SetGlobalDisable(void);
void    Protection_SetGlobalEnable(void);
uint8_t Protection_IsGlobalDisabled(void);

#endif /* __PROTECTION_H__ */
