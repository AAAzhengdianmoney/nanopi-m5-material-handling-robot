#ifndef __MOTION_TRACKER_H
#define __MOTION_TRACKER_H

#include <stdint.h>

/* =================================================================
 * 校准反馈标识 (motion_tracker.c 中定义)
 * ================================================================= */
extern volatile int8_t  calib_feedback_pose;
extern volatile uint8_t calib_is_active;
extern volatile uint8_t mag_calib_feedback;

typedef struct {
    float AX, AY, AZ;       /* 加速度计 (g) */
    float GX, GY, GZ;       /* 陀螺仪 (dps) */
    float T;                /* 温度 (°C) */
    float MX, MY, MZ;       /* 磁力计 (uT) */
    float mag_yaw;          /* 磁力计推算 Yaw (度, -180~180) */
    int16_t MX_raw, MY_raw, MZ_raw; /* 磁力计原始ADC */
    int16_t ICM_ax_raw, ICM_ay_raw, ICM_az_raw; /* ICM20602 加速度原始ADC */
    int16_t ICM_gx_raw, ICM_gy_raw, ICM_gz_raw; /* ICM20602 陀螺原始ADC */
    float QW, QX, QY, QZ;   /* 四元数 */
    float P, R, Y;          /* 欧拉角：俯仰Pitch、滚转Roll、偏航Yaw (度) */
    float DX, DY, DZ;       /* 位移 (m) — 纯惯导积分 */
    float KX, KY;           /* EKF 融合位置 (m) — IMU + 轮式里程计 */
    float KVX, KVY;         /* 卡尔曼滤波速度 (m/s) */
    float gyro_bias_z;      /* 在线估计的陀螺 Z 零偏 (dps) */
    uint32_t C;             /* 采样计数 */
    uint8_t mag_ok;         /* 磁力计读成功标志 */
    uint8_t mag_st2;        /* 磁力计 ST2 寄存器值 */
    uint8_t is_still;       /* 静止标志: 0=运动, 1=静止 */
} motion_data_t;

void motion_tracker_init(void);
void motion_tracker_update(void);
void motion_tracker_reset_attitude(void);
void motion_tracker_reset_position(void);
void motion_tracker_reset_kf(void);
void motion_tracker_calibrate_mag(void);
void motion_tracker_recalibrate_gyro(void);
const motion_data_t* motion_tracker_get_data(void);

/* 轮式里程计融合 — 每帧调用以替代加速度积分 */
void motion_tracker_feed_odom(float vx_body, float vy_body, float wz_body, int odom_valid);

/* =================================================================
 *  传感器校准接口 (VOFA+ 触发, 自动识别姿态)
 *    CALIB!  → 启动六面校准准备
 *    POSE!   → 自动采样并识别当前哪个轴朝上/下 (重复6个不同方向)
 *  6个姿态全部采集后自动计算 bias/scale 并输出结果
 * ================================================================= */
void motion_tracker_start_calibration(void);
void motion_tracker_capture_auto_pose(void);

/* 校准后的参数 (外部可读, 用于固化到宏) */
extern float accel_bias_cal[3];
extern float accel_scale_cal[3];
extern float gyro_offset_cal[3];

#endif /* __MOTION_TRACKER_H */