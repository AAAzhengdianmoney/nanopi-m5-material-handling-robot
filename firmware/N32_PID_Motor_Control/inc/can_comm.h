#ifndef __CAN_COMM_H__
#define __CAN_COMM_H__

#include "n32g45x.h"

/* ============================================================
 *  CAN总线协议 - 麦克纳姆轮四电机分布式驱动
 * ============================================================
 *
 * 架构: H750上位机 + 4块驱动板 (ID=1~4)
 *       所有板子挂在同一条CAN总线上
 *       每块板子通过芯片UID查映射表确定自己的ID (见bsp.h)
 *
 * 波特率: 1Mbps
 *
 * CAN ID分配:
 *   0x101~0x104 - 电机状态上报 (对应ID=1~4)
 *   0x200       - 广播命令 (所有板子接收)
 *   0x201~0x204 - 单板速度命令 (对应ID=1~4)
 *   0x300       - 麦克纳姆轮底盘运动命令 (vx, vy, ω)
 *   0x310       - 4轮同步速度广播 (主控板计算后下发, 所有板同步执行)
 *   0x401~0x404 - PID参数设置命令 (对应ID=1~4)
 *   0x501~0x504 - PID参数上报 (对应ID=1~4)
 *   0x600       - 故障广播 (任一板检测到故障后广播, 所有板同步停机)
 *   0x700       - 全局控制命令 (使能/失能/复位等广播控制)
 *
 * ============================================================
 *  命令帧格式
 * ============================================================
 *
 * 1. 单板/广播速度命令 (ID=0x200/0x20x, DLC=8):
 *    Byte 0..1: target_rpm    (int16, little-endian)
 *    Byte 2:    control_mode   (0=速度, 1=位置)
 *    Byte 3:    cmd_flags      (bit0=清除保护)
 *    Byte 4..7: target_position (int32, little-endian, 位置模式用)
 *
 * 2. 麦克纳姆轮底盘运动命令 (ID=0x300, DLC=8):
 *    Byte 0..1: vx             (int16, 小端, 单位: mm/s, 正=前进)
 *    Byte 2..3: vy             (int16, 小端, 单位: mm/s, 正=向左)
 *    Byte 4..5: omega          (int16, 小端, 单位: mrad/s, 正=逆时针左转)
 *    Byte 6:    cmd_flags      (bit0=清除保护, bit1=急停)
 *    Byte 7:    保留
 *
 * 3. 4轮同步速度广播 (ID=0x310, DLC=8):
 *    主控板(1号板)计算全局斜坡后, 通过此帧同步下发4轮目标速度
 *    所有板子收到后直接使用对应轮子的速度, 跳过本地运动学和斜坡
 *    Byte 0..1: rpm_LF  (int16, 小端, 左前轮目标RPM)
 *    Byte 2..3: rpm_RF  (int16, 小端, 右前轮目标RPM)
 *    Byte 4..5: rpm_LR  (int16, 小端, 左后轮目标RPM)
 *    Byte 6..7: rpm_RR  (int16, 小端, 右后轮目标RPM)
 *
 * 4. PID参数设置 (ID=0x40x, DLC=8):
 *    Byte 0:   pid_select  (0=速度环, 1=位置环)
 *    Byte 1:   cmd_flags   (bit0=应用, bit1=复位, bit2=读请求)
 *    Byte 2~3: Kp (int16 小端, 放大1000倍)
 *    Byte 4~5: Ki (int16 小端, 放大1000倍)
 *    Byte 6~7: Kd (int16 小端, 放大1000倍)
 *
 * 5. 故障广播 (ID=0x600, DLC=2):
 *    Byte 0: source_node_id (uint8, 故障源节点ID = 1~4)
 *    Byte 1: fault_flags    (uint8, 故障标志, 同状态帧prot_flags定义)
 *
 * 6. 全局控制命令 (ID=0x700, DLC=1):
 *    Byte 0: ctrl_cmd (0x01=全局使能, 0x02=全局失能, 0x03=故障复位)
 *
 *
 * ============================================================
 *  状态帧格式 (ID=0x10x, DLC=8) - 各驱动板->H750
 * ============================================================
 *   每块板子每100ms发送自身运动信息给H750
 *   Byte 0..1: actual_rpm     (int16, 小端, 实际转速, 正=正转)
 *   Byte 2..3: target_rpm     (int16, 小端, 目标转速, 正=正转)
 *   Byte 4..5: angle          (uint16, 编码器角度 0-16383)
 *   Byte 6:    status         (0=停转,1=正转,2=反转,3=保护)
 *   Byte 7:    prot_flags     (bit0=堵转,bit1=超速,bit2=DIAG,bit7=编码器)
 * ============================================================ */

/* CAN节点ID (运行时由UID查映射表赋值, 见bsp.c) */
/* can_node_id: 0=未映射, 1~4=对应轮子 LF/RF/LR/RR */

/* CAN ID范围 */
#define CAN_ID_DATA_BASE        0x100   /* 状态上报基地址 */
#define CAN_ID_CMD_BASE         0x200   /* 单板命令基地址 */
#define CAN_ID_CMD_BROADCAST    0x200   /* 广播命令 */
#define CAN_ID_CHASSIS_CMD      0x300   /* 麦克纳姆轮底盘运动命令 */
#define CAN_ID_SYNC_SPEED       0x310   /* 4轮同步速度广播 (主控板下发) */
#define CAN_ID_PID_BASE         0x400   /* PID参数设置基地址 */
#define CAN_ID_PID_DATA_BASE    0x500   /* PID参数上报基地址 */
#define CAN_ID_FAULT_BROADCAST  0x600   /* 故障广播 (任一板故障, 所有板停机) */
#define CAN_ID_GLOBAL_CTRL      0x700   /* 全局控制命令 (使能/失能/复位) */

/* 计算本板的上报ID和命令ID */
#define CAN_ID_MOTOR_DATA       (CAN_ID_DATA_BASE + can_node_id)
#define CAN_ID_MOTOR_CMD        (CAN_ID_CMD_BASE  + can_node_id)
#define CAN_ID_PID_CMD          (CAN_ID_PID_BASE  + can_node_id)
#define CAN_ID_PID_DATA         (CAN_ID_PID_DATA_BASE + can_node_id)

/* 注意: 上面的宏使用变量 can_node_id (uint8_t), 不是宏常量
 * 因为ID是运行时从GPIO读取的 */

/* 电机状态码 */
#define MOTOR_STATUS_STOPPED     0
#define MOTOR_STATUS_CW          1
#define MOTOR_STATUS_CCW         2
#define MOTOR_STATUS_PROTECT     3

/* 保护标志位 (Byte 7) */
#define PROT_FLAG_STALL          0x01   /* 堵转 */
#define PROT_FLAG_OVERSPEED      0x02   /* 超速 */
#define PROT_FLAG_TMC_DIAG       0x04   /* TMC DIAG错误 */
#define PROT_FLAG_POS_LIMIT      0x08   /* 软件限位 */
#define PROT_FLAG_MOTION_TIMEOUT 0x10   /* 运动超时 */
#define PROT_FLAG_ENCODER        0x80   /* 编码器错误 */

/* 底盘命令标志位 (Byte 6) */
#define CHASSIS_CMD_CLEAR_PROT   0x01
#define CHASSIS_CMD_EMERGENCY    0x02

/* PID选择 */
#define PID_SELECT_SPEED        0   /* 速度环 */
#define PID_SELECT_POSITION     1   /* 位置环 */

/* PID参数命令标志 (Byte 1) */
#define PID_CMD_APPLY           0x01  /* 应用参数 */
#define PID_CMD_RESET           0x02  /* 复位PID */
#define PID_CMD_READ_REQ        0x04  /* 请求上报当前参数 */

/* 全局控制命令 (Byte 0 of 0x700) */
#define GLOBAL_CMD_ENABLE       0x01  /* 全局使能所有电机 */
#define GLOBAL_CMD_DISABLE      0x02  /* 全局失能所有电机 */
#define GLOBAL_CMD_FAULT_RESET  0x03  /* 全局故障复位 */

/* ========== 电机状态结构体 (主控板用于汇总4轮状态) ========== */
typedef struct
{
    int16_t  rpm;         /* 实际转速 (编码器测量) */
    int16_t  target_rpm; /* 目标转速 (斜坡后) */
    uint16_t angle;       /* 编码器角度 0-16383 */
    uint8_t  status;      /* 电机状态码 */
    uint8_t  prot_flags;  /* 保护标志 */
    uint8_t  valid;       /* 数据是否有效 (1=已收到) */
    uint16_t age;         /* 数据年龄 (每PID周期+1, 收到新数据清0) */
} MotorStatus_TypeDef;

/* 主控板汇总的4路电机状态 [0]=LF [1]=RF [2]=LR [3]=RR */
extern MotorStatus_TypeDef motor_status_all[4];

/* ========== 全局变量 ========== */
extern uint8_t can_node_id;   /* 运行时的节点ID (从GPIO读取) */

/* ========== 函数声明 ========== */
void CAN_Comm_Init(void);

/* 发送本板电机状态数据 (ID=0x10x, 含实际/目标转速+角度+状态) */
void CAN_SendMotorData(int16_t actual_rpm, int16_t target_rpm,
                       uint16_t angle, uint8_t status, uint8_t prot_flags);

/* 发送单板速度命令 (给指定电机ID) */
void CAN_SendMotorCmd(uint8_t motor_id, int16_t target_rpm,
                      uint8_t mode, uint8_t clear_prot, int32_t target_pos);

/* 发送广播速度命令 (所有电机) */
void CAN_SendBroadcastCmd(int16_t target_rpm, uint8_t mode,
                          uint8_t clear_prot, int32_t target_pos);

/* 发送麦克纳姆轮底盘运动命令 */
void CAN_SendChassisCmd(int16_t vx_mm_s, int16_t vy_mm_s,
                        int16_t omega_mrad_s, uint8_t flags);

/* 发送4轮同步速度广播 (主控板用) */
void CAN_SendSyncSpeed(int16_t rpm_lf, int16_t rpm_rf,
                       int16_t rpm_lr, int16_t rpm_rr);

/* 发送PID参数上报 */
void CAN_SendPIDData(uint8_t pid_select, int16_t kp_x1000, int16_t ki_x1000,
                     int16_t kd_x1000, int16_t integral_limit_x1000);

/* 发送故障广播 (检测到故障时调用, 通知所有板子停机) */
void CAN_SendFaultBroadcast(uint8_t source_id, uint8_t fault_flags);

/* 发送全局控制命令 */
void CAN_SendGlobalCtrl(uint8_t ctrl_cmd);

#endif /* __CAN_COMM_H__ */
