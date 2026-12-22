#ifndef CHASSIS_CONTROL_H
#define CHASSIS_CONTROL_H

#include "stm32h7xx_hal.h"

#ifdef __cplusplus
extern "C" {
#endif

#define MOTOR_COUNT          4U
#define SYNC_PERIOD_MS       50U
#define LINK_PERIOD_MS       20U

void chassis_control_init(FDCAN_HandleTypeDef *hfdcan);
void chassis_control_update(void);

void chassis_set_velocity(float vx, float vy, float w);
void chassis_set_position(uint8_t m, int32_t pos, uint16_t max_pps);
void chassis_set_torque(uint8_t m, int16_t torque_milli, uint16_t kp, uint16_t kd);
void chassis_set_lin_speed(uint8_t m, int16_t mm_s, uint16_t max_rpm);
void chassis_param_read(uint8_t m, uint8_t idx);
void chassis_param_write(uint8_t m, uint8_t idx, float value, int persist);
void chassis_stop(void);
void chassis_estop(const char *why);
void chassis_clear_fault(void);
void chassis_reset_ekf(void);

/* PARAM 参数号 (0~13), 与驱动板固件对齐 */
#define CH_PARAM_SPD_KP        0U
#define CH_PARAM_SPD_KI        1U
#define CH_PARAM_POS_KP        2U
#define CH_PARAM_POS_KI        3U
#define CH_PARAM_RPM_MAX       4U
#define CH_PARAM_POS_RPM_MAX   5U
#define CH_PARAM_SC_AMAX       6U
#define CH_PARAM_SC_JMAX       7U
#define CH_PARAM_POS_DONE_CNT  8U
#define CH_PARAM_POS_DONE_MS   9U
#define CH_PARAM_IRUN_MA       10U
#define CH_PARAM_WHEEL_R       11U
#define CH_PARAM_SGTHRS        12U
#define CH_PARAM_TCOOLTHRS     13U

void chassis_on_can_rx(uint32_t id, const uint8_t *d8);

int chassis_is_fault(void);
int chassis_is_running(void);
float chassis_get_vx(void);
float chassis_get_vy(void);

/* 轮式里程计接口 — 供 IMU 融合使用 */
int   chassis_get_wheel_pps(int32_t *pps);                /* 输出 4 轮 PPS, 返回在线轮数 */
void  chassis_mecanum_forward(const int32_t *pps,
                              float *vx, float *vy, float *wz);  /* 麦轮正解 → 车体速度(m/s, rad/s) */

/* 丝杆电机 (MOTOR_ID=4, 节点4) — 位置模式, 与麦轮同 N32 协议 */
void  chassis_screw_pos(int32_t pos, uint16_t max_pps);   /* POS_CMD 绝对目标(编码器计数) */
int   chassis_screw_get_pos(int32_t *pos);                /* 读当前计数, 返回在线(1/0) */

/* X28S 伸缩电机 (ZDT 闭环步进, 扩展帧 + 固定 0x6B 校验) */
void  x28s_enable(uint8_t enable);                        /* F3 AB 使能(锁轴)/失能 */
void  x28s_position(uint8_t dir, uint16_t speed_rpm, int32_t pulses);  /* FD 位置模式(相对当前) */
void  x28s_stop(void);                                    /* FE 98 立即停止 */

#ifdef __cplusplus
}
#endif

#endif