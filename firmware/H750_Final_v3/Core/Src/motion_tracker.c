/**
 * @file    motion_tracker.c
 * @brief   运动跟踪系统 v3 - 使用AK09911C驱动库
 *          - ICM20602 (SPI1, PC4_CS): 加速度计+陀螺仪
 *          - AK09911C (I2C1): 磁力计 (外部驱动库)
 *          - PMW3901 (SPI4, PE4_CS): 光流传感器
 *
 *          网表确认: PA5=SCK, PA6=MISO, PA7=MOSI, PC4=CS, PB0=INT
 */
#include "motion_tracker.h"
#include "AK09911C.h"
#include "main.h"
#include <string.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>

extern SPI_HandleTypeDef hspi1;
extern I2C_HandleTypeDef hi2c1;
extern void uart2_printf(const char *fmt, ...);

/* ==================== ICM20602 参数与寄存器 ==================== */
#define ACCEL_LSB_PER_G        4096.0f   /* ±8g */
#define GYRO_LSB_PER_DPS       16.4f     /* ±2000dps */
#define DEG_TO_RAD             0.01745329252f
#define RAD_TO_DEG             57.29578f
#define TEMP_LSB               326.8f
#define TEMP_OFFSET            25.0f
#define SPI_TIMEOUT            500

#define ICM_REG_PWR_MGMT1      0x6B
#define ICM_REG_PWR_MGMT2      0x6C
#define ICM_REG_ACCEL_XOUT_H   0x3B
#define ICM_REG_TEMP_OUT_H     0x41
#define ICM_REG_GYRO_XOUT_H    0x43
#define ICM_REG_GYRO_CONFIG    0x1B
#define ICM_REG_ACCEL_CONFIG   0x1C
#define ICM_REG_ACCEL_CONFIG_2 0x1D
#define ICM_REG_CONFIG          0x1A
#define ICM_REG_SMPLRT_DIV      0x19
#define ICM_REG_WHO_AM_I       0x75

/* =================================================================
 *  [六面校准 + 陀螺零偏] 开关
 *
 *  1 = 启动时执行完整六面校准 (VOFA+ 发送 CALIB! 触发)
 *  0 = 使用下方固化参数, 校准代码不编译, 不占资源
 * ================================================================= */
#define ENABLE_CALIBRATION      0   /* 1=开机后需要手动CALIB!, 0=直接用以下固化参数 */

/* =================================================================
 *  固化校准参数 (取自上次校准的串口输出)
 *  格式: motion_tracker_init 中直接赋值给变量
 *  只在 ENABLE_CALIBRATION == 0 时生效
 *
 *  ACCEL: 先减 bias 再乘 scale: acc_cal = (raw_g - bias) * scale
 *  GYRO: 直接减 bias:          gyro_cal = raw_dps - bias
 *
 *  复制以下数值, 粘贴到右侧宏中即可固化
 * ================================================================= */
#define ACCEL_BIAS_X    -0.0027f
#define ACCEL_BIAS_Y    -0.0248f
#define ACCEL_BIAS_Z    -0.0003f
#define ACCEL_SCALE_X   1.0012f
#define ACCEL_SCALE_Y   1.0091f
#define ACCEL_SCALE_Z   1.0018f
#define GYRO_BIAS_X     0.3699f
#define GYRO_BIAS_Y     -0.2907f
#define GYRO_BIAS_Z     0.2646f

/* 六面采集: 每个姿态采集帧数 (60帧×6ms ≈ 0.36s/姿态, 快速响应) */
#define CALIB_SAMPLES   60
#define CALIB_DELAY_MS  6       /* 帧间隔 (ms) */

/* ==================== 常量 ==================== */
#define GRAVITY                9.80665f  /* 重力加速度 m/s² */

/* ==================== 全局变量 (extern 可读) ==================== */
float accel_bias_cal[3]  = {0, 0, 0};    /* 加速度零偏 (g) */
float accel_scale_cal[3] = {1.0f, 1.0f, 1.0f};  /* 加速度缩放 */
float gyro_offset_cal[3] = {0, 0, 0};  /* 陀螺零偏 (dps) */
/* VOFA+ 校准可视反馈: -1=无反馈, 0~5=刚采集的姿态索引 (主循环会检查并在3D立方体上显示效果) */
volatile int8_t  calib_feedback_pose = -1;
volatile uint8_t calib_is_active     =  0;
volatile uint8_t mag_calib_feedback  =  0;

/* ==================== 静态变量 ==================== */
static motion_data_t data;
static uint8_t initialized      = 0;

/* AK09911C 设备实例 */
static AK09911C_Dev_t mag_dev;
static uint8_t mag_available    = 0;

/* =================================================================
 *  >>> 固定参数 <<<
 *
 *  以下参数在编译时固化, 运行时不可修改
 * ================================================================= */
static const float BETA_STATIC           = 0.04f;
static const float BETA_MOTION           = 0.25f;
static const float GYRO_ALPHA            = 0.6f;
static const float MAG_YAW_RATE_MOVE      = 0.30f;
static const float MAG_YAW_RATE_STILL     = 0.005f;
static const float MOTION_ACC_TH         = 0.03f;   /* 0.03g 加速度 → 运动 */
static const float MOTION_GYRO_TH        = 1.0f;    /* 1.0 dps 角速度 → 运动 */
static const float MOTION_CNT_TH         = 1.0f;    /* 1帧即确认运动 */
static const uint8_t MOTION_IDLE_MAX     = 2;        /* 停止后 40ms 立刻冻结 */
// static const float YAW_BLEND_FRAMES      = 2.0f;

/* ================================================================= */

/* Madgwick 运行时增益 (在 motion_tracker_init 中初始化为 BETA_STATIC) */
static float beta               = 0.04f;
static uint32_t last_dwt_cnt    = 0;    /* DWT 周期计数, 高精度 dt */

/* 加速度 LPF 系数 (自适应: 静止=0.2, 运动=0.5~0.7) */
static float acc_alpha          = 0.2f;

/* 加速度低通滤波状态 */
static float accel_filtered[3]  = {0};
/* 陀螺仪低通滤波状态 */
static float gyro_filtered[3]   = {0};

/* ==== 2D EKF 多源融合: 轮式里程计(车体速度) + IMU 航向(yaw) ====
 * 状态 x = [X, Y, VX, VY, YAW]
 *   X/Y   世界系位置 (m)      VX/VY 世界系速度 (m/s)      YAW 航向 (rad)
 * 预测 : 恒定速度 + 陀螺 z 角速度前向积分
 * 观测 : ① IMU 航向 yaw  ② 轮式里程计车体速度(含打滑自适应权)
 * 采用顺序标量更新 (各观测对角 R), 数值稳定;
 * 任一路掉线只去掉对应观测, 不停摆也无坐标跳变。
 */
static int   kf_inited = 0;
static float kf_x = 0, kf_y = 0, kf_vx = 0, kf_vy = 0, kf_yaw = 0;
static float kfP[25];              /* 5x5 协方差, 行主序 */
static float kf_obs_vb = 0;        /* 车体线速度 Vx 观测 (m/s) */
static float kf_obs_wb = 0;        /* 车体线速度 Vy 观测 (m/s) */
static int   kf_obs_valid = 0;     /* 轮式 odom 有效 */

__attribute__((section(".itcm"))) static void kf_reset(float x, float y, float yaw_rad)
{
    kf_x = x; kf_y = y; kf_vx = 0; kf_vy = 0; kf_yaw = yaw_rad;
    for (int i = 0; i < 25; i++) kfP[i] = 0.0f;
    kfP[0] = kfP[6] = 1e-3f;      /* 位置初始不确定 */
    kfP[12] = kfP[18] = 1e2f;     /* 速度初始大不确定 */
    kfP[24] = (0.35f*0.35f);      /* yaw 不确定 ~20 */
    kf_inited = 1;
}

/* EKF 预测: 恒定速度 + 陀螺 z 前向, 过程噪声 Q 对角 */
__attribute__((section(".itcm"))) static void ekf_predict(float dt, float gyroZ)
{
    float tmp[25];
    for (int i = 0; i < 25; i++) tmp[i] = kfP[i];
    for (int l = 0; l < 5; l++) {            /* 行变换 tmp = F*P */
        tmp[0*5+l] = kfP[0*5+l] + dt*kfP[2*5+l];
        tmp[1*5+l] = kfP[1*5+l] + dt*kfP[3*5+l];
    }
    for (int r = 0; r < 5; r++) {            /* 列变换 P = tmp*F^T */
        float t0=tmp[r*5+0], t1=tmp[r*5+1], t2=tmp[r*5+2], t3=tmp[r*5+3], t4=tmp[r*5+4];
        kfP[r*5+0] = t0 + dt*t2;
        kfP[r*5+1] = t1 + dt*t3;
        kfP[r*5+2] = t2;
        kfP[r*5+3] = t3;
        kfP[r*5+4] = t4;
    }
    kf_x   += kf_vx*dt;
    kf_y   += kf_vy*dt;
    kf_yaw += gyroZ*dt;
    kfP[12] += 4.0f*dt;                      /* vx 随机游走 */
    kfP[18] += 4.0f*dt;                      /* vy 随机游走 */
    kfP[24] += 0.5f*dt;                      /* yaw 过程噪声 */
}

/* 顺序标量 EKF 更新: z=观测, h[5]=观测梯度(行), R=观测噪声 */
__attribute__((section(".itcm"))) static void ekf_update_scalar(float z, const float h[5], float R)
{
    float v[5], s = 0.0f;
    for (int j = 0; j < 5; j++) {            /* v = P*h' */
        float acc = 0.0f;
        for (int i = 0; i < 5; i++) acc += kfP[j*5+i]*h[i];
        v[j] = acc;
    }
    float hx = h[0]*kf_x + h[1]*kf_y + h[2]*kf_vx + h[3]*kf_vy + h[4]*kf_yaw;
    for (int i = 0; i < 5; i++) s += h[i]*v[i];
    s += R;
    float innov = z - hx;
    for (int j = 0; j < 5; j++) {            /* K = v/s, 更新状态 */
        float kj = v[j]/s;
        if      (j==0) kf_x   += kj*innov;
        else if (j==1) kf_y   += kj*innov;
        else if (j==2) kf_vx  += kj*innov;
        else if (j==3) kf_vy  += kj*innov;
        else           kf_yaw += kj*innov;
    }
    for (int i = 0; i < 5; i++)              /* P -= K*v' */
        for (int l = 0; l < 5; l++)
            kfP[i*5+l] -= (v[i]/s)*v[l];
}

/* 纯惯导积分状态 (供 reset 函数访问) */
static float imu_vel_x = 0.0f, imu_vel_y = 0.0f;
static float imu_pos_x = 0.0f, imu_pos_y = 0.0f;

/* 运动检测状态机 */
static uint8_t  motion_state     = 0;
static uint32_t motion_idle_cnt  = 0;

/* 在线陀螺 Z 零偏估计 (静止时收集数据) */
static float    gyro_z_stationary_sum = 0.0f;
static uint32_t gyro_z_stationary_cnt = 0;

/* 磁力计硬铁校准 */
static float mag_hard_iron[3]   = {0.0f, 0.0f, 0.0f};
static uint8_t mag_calibrated   = 0;

/* ZERO! 指令的磁航向原点:
 *   yaw_origin = ZERO! 时的绝对磁航向 (零倾角下)
 *   之后所有磁修正: dyaw = (mag_yaw - yaw_origin) - curr_Y
 *   即 mag_yaw - yaw_origin 表示"相对 ZERO! 方向的偏移"
 */
static float    yaw_origin          = 0.0f;
static uint8_t  yaw_from_mag_init   = 0;   /* 第一帧磁力计锁标志 */

/* yaw 稳定滤波状态 (文件级, 供 reset_attitude 复位) */
static float    yaw_stable          = 0.0f;
static uint8_t  yaw_stable_init     = 0;

/* ==================== 内部函数声明 ==================== */
static void ICM_WriteReg(uint8_t reg, uint8_t val);
static void ICM_ReadMulti(uint8_t reg, uint8_t *buf, uint8_t len);
static void ICM_ReadAll(uint8_t buf[14]);
static void ICM_Init(void);
__attribute__((section(".itcm"))) static float invSqrt(float x);
__attribute__((section(".itcm"))) static void MadgwickUpdate(float gx, float gy, float gz,
                           float ax, float ay, float az, float dt);

/* ==================== SPI 底驱 (ICM20602 on PC4) ==================== */
static inline void CS_Low(void)  { HAL_GPIO_WritePin(ICM20602_CS_GPIO_Port, ICM20602_CS_Pin, GPIO_PIN_RESET); }
static inline void CS_High(void) { HAL_GPIO_WritePin(ICM20602_CS_GPIO_Port, ICM20602_CS_Pin, GPIO_PIN_SET); }

static void ICM_WriteReg(uint8_t reg, uint8_t val)
{
    uint8_t dat[2];
    dat[0] = reg & 0x7F;
    dat[1] = val;
    CS_Low();
    HAL_SPI_Transmit(&hspi1, dat, 2, SPI_TIMEOUT);
    CS_High();
}

static void ICM_ReadMulti(uint8_t reg, uint8_t *buf, uint8_t len)
{
    /* STM32H7 FIFO 模式下 tx/rx 必须分缓冲区 */
    if (len > 14) len = 14;
    uint8_t tx[15], rx[15];
    tx[0] = reg | 0x80;
    memset(&tx[1], 0xFF, len);
    memset(rx, 0, sizeof(rx));
    CS_Low();
    HAL_SPI_TransmitReceive(&hspi1, tx, rx, len + 1, SPI_TIMEOUT);
    CS_High();
    memcpy(buf, &rx[1], len);
}

static void ICM_ReadAll(uint8_t buf[14])
{
    ICM_ReadMulti(ICM_REG_ACCEL_XOUT_H, buf, 14);
}

/* ==================== ICM20602 初始化（参考逐飞驱动） ==================== */
static void ICM_Init(void)
{
    uint8_t val = 0;
    int retries;

    /* 0. 先多清几次 SPI 总线（发送空字节，确保器件接口同步） */
    for (int i = 0; i < 8; i++) {
        CS_Low();
        uint8_t dummy = 0xFF;
        HAL_SPI_Transmit(&hspi1, &dummy, 1, SPI_TIMEOUT);
        CS_High();
    }

    /* 1. 强制复位 ICM20602 (Device Reset)，不管 WHO_AM_I 是否读出 */
    ICM_WriteReg(ICM_REG_PWR_MGMT1, 0x80);
    HAL_Delay(100);  /* 复位需要 ~100ms */

    /* 2. 读复位后状态 */
    ICM_ReadMulti(ICM_REG_PWR_MGMT1, &val, 1);
    uart2_printf("[MT] ICM PWR_MGMT_1 after reset=0x%02X\r\n", val);

    /* 3. 唤醒 (写 0x01 退出睡眠) */
    ICM_WriteReg(ICM_REG_PWR_MGMT1, 0x01);
    HAL_Delay(2);

    /* 4. WHO_AM_I 检测 (最多5次, 不阻塞) */
    retries = 5;
    do {
        ICM_ReadMulti(ICM_REG_WHO_AM_I, &val, 1);
        if (val == 0x12) break;
        HAL_Delay(2);
    } while (--retries);
    uart2_printf("[MT] ICM WHO_AM_I=0x%02X, retries=%d\r\n", val, 5 - retries);

    if (val != 0x12) {
        uart2_printf("[MT] ICM20602 not found, skip\r\n");
        return;
    }

    /* 5. 配置 (逐飞参数) */
    ICM_WriteReg(ICM_REG_PWR_MGMT2,      0x00);
    ICM_WriteReg(ICM_REG_CONFIG,         0x03);  /* DLPF_CFG=3 → 陀螺41Hz, 加速度42Hz */
    ICM_WriteReg(ICM_REG_SMPLRT_DIV,     0x07);
    ICM_WriteReg(ICM_REG_GYRO_CONFIG,    0x18);
    ICM_WriteReg(ICM_REG_ACCEL_CONFIG,   0x10);
    ICM_WriteReg(ICM_REG_ACCEL_CONFIG_2, 0x03);
    uart2_printf("[MT] ICM20602 init done\r\n");
}

/* ==================== 快速逆平方根 ==================== */
__attribute__((section(".itcm"))) static float invSqrt(float x)
{
    union { float f; int32_t i; } u;
    float xhalf = 0.5f * x;
    u.f = x;
    u.i = 0x5f3759df - (u.i >> 1);
    x = u.f;
    x = x * (1.5f - xhalf * x * x);
    return x;
}

/* ==================== Madgwick AHRS 姿态滤波 (6-DOF, 梯度下降) ==================== */
__attribute__((section(".itcm"))) static void MadgwickUpdate(float gx, float gy, float gz,
                           float ax, float ay, float az, float dt)
{
    float recipNorm;
    float s0, s1, s2, s3;
    float qDot1, qDot2, qDot3, qDot4;
    float _2qw, _2qx, _2qy, _2qz, _4qw, _4qx, _4qy, _8qx, _8qy;
    float qwqw, qxqx, qyqy, qzqz;
    float q0 = data.QW, q1 = data.QX, q2 = data.QY, q3 = data.QZ;

    /* gyro 输入为 rad/s */
    qDot1 = 0.5f * (-q1 * gx - q2 * gy - q3 * gz);
    qDot2 = 0.5f * (q0 * gx + q2 * gz - q3 * gy);
    qDot3 = 0.5f * (q0 * gy - q1 * gz + q3 * gx);
    qDot4 = 0.5f * (q0 * gz + q1 * gy - q2 * gx);

    if (!(ax == 0.0f && ay == 0.0f && az == 0.0f)) {
        recipNorm = invSqrt(ax * ax + ay * ay + az * az);
        ax *= recipNorm; ay *= recipNorm; az *= recipNorm;

        _2qw = 2.0f * q0;  _2qx = 2.0f * q1;
        _2qy = 2.0f * q2;  _2qz = 2.0f * q3;
        _4qw = 4.0f * q0;  _4qx = 4.0f * q1;
        _4qy = 4.0f * q2;
        _8qx = 8.0f * q1;  _8qy = 8.0f * q2;
        qwqw = q0 * q0;    qxqx = q1 * q1;
        qyqy = q2 * q2;    qzqz = q3 * q3;

        s0 = _4qw * qyqy + _2qy * ax + _4qw * qxqx - _2qx * ay;
        s1 = _4qx * qzqz - _2qz * ax + 4.0f * qwqw * q1 - _2qw * ay - _4qx + _8qx * qxqx + _8qx * qyqy + _4qx * az;
        s2 = 4.0f * qwqw * q2 + _2qw * ax + _4qy * qzqz - _2qz * ay - _4qy + _8qy * qxqx + _8qy * qyqy + _4qy * az;
        s3 = 4.0f * qxqx * q3 - _2qx * ax + 4.0f * qyqy * q3 - _2qy * ay;
        recipNorm = invSqrt(s0 * s0 + s1 * s1 + s2 * s2 + s3 * s3);
        s0 *= recipNorm; s1 *= recipNorm; s2 *= recipNorm; s3 *= recipNorm;

        qDot1 -= beta * s0;
        qDot2 -= beta * s1;
        qDot3 -= beta * s2;
        qDot4 -= beta * s3;
    }

    q0 += qDot1 * dt; q1 += qDot2 * dt;
    q2 += qDot3 * dt; q3 += qDot4 * dt;

    recipNorm = invSqrt(q0 * q0 + q1 * q1 + q2 * q2 + q3 * q3);
    data.QW = q0 * recipNorm; data.QX = q1 * recipNorm;
    data.QY = q2 * recipNorm; data.QZ = q3 * recipNorm;
}

/* ==================== 初始化 ==================== */
void motion_tracker_init(void)
{
    uart2_printf("[MT] === Motion Tracker v5 Init ===\r\n");

    memset(&data, 0, sizeof(data));
    data.QW = 1.0f;

    /* 使能 DWT 周期计数, 供 update() 计算高精度 dt (否则 dt 恒为 0.02) */
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CTRL      |= DWT_CTRL_CYCCNTENA_Msk;
    DWT->CYCCNT     = 0;
    last_dwt_cnt    = 0;

    /* ---------- 1. ICM20602 初始化 ---------- */
    ICM_Init();

    /* ---------- 2. 传感器校准 ----------
     * ENABLE_CALIBRATION = 1 → 运行六面+陀螺校准 (VOFA+ CALIB! 触发)
     *                     = 0 → 使用下方固化宏, 不校准
     * --------------------------------------------------------------- */
#if ENABLE_CALIBRATION
    /* 是否开机自动启动校准? 如果需要, 打开下面注释; 否则通过 VOFA+ CALIB! 手动触发 */
    /* motion_tracker_start_calibration(); */
#else
    /* 使用固化参数 (从宏复制) */
    accel_bias_cal[0]  = ACCEL_BIAS_X;
    accel_bias_cal[1]  = ACCEL_BIAS_Y;
    accel_bias_cal[2]  = ACCEL_BIAS_Z;
    accel_scale_cal[0] = ACCEL_SCALE_X;
    accel_scale_cal[1] = ACCEL_SCALE_Y;
    accel_scale_cal[2] = ACCEL_SCALE_Z;
    gyro_offset_cal[0] = GYRO_BIAS_X;
    gyro_offset_cal[1] = GYRO_BIAS_Y;
    gyro_offset_cal[2] = GYRO_BIAS_Z;

    uart2_printf("[MT] Using hardcoded calib params\r\n");
    uart2_printf("[MT]   Accel bias: X=%.4f Y=%.4f Z=%.4f\r\n",
                 accel_bias_cal[0], accel_bias_cal[1], accel_bias_cal[2]);
    uart2_printf("[MT]   Accel scale: X=%.4f Y=%.4f Z=%.4f\r\n",
                 accel_scale_cal[0], accel_scale_cal[1], accel_scale_cal[2]);
    uart2_printf("[MT]   Gyro bias: X=%.4f Y=%.4f Z=%.4f\r\n",
                 gyro_offset_cal[0], gyro_offset_cal[1], gyro_offset_cal[2]);
#endif

    /* ---------- 3. 初始姿态对齐 (加速度计) ---------- */
    uart2_printf("[MT] Initial attitude alignment...\r\n");
    {
        uint8_t raw[14];
        ICM_ReadAll(raw);
        int16_t ax_init = (int16_t)(((uint16_t)raw[0] << 8) | raw[1]);
        int16_t ay_init = (int16_t)(((uint16_t)raw[2] << 8) | raw[3]);
        int16_t az_init = (int16_t)(((uint16_t)raw[4] << 8) | raw[5]);

        float ax_g = (float)ax_init / ACCEL_LSB_PER_G - accel_bias_cal[0];
        float ay_g = (float)ay_init / ACCEL_LSB_PER_G - accel_bias_cal[1];
        float az_g = (float)az_init / ACCEL_LSB_PER_G - accel_bias_cal[2];

        float init_roll  = atan2f(ay_g, az_g);
        float init_pitch = atan2f(-ax_g, sqrtf(ay_g * ay_g + az_g * az_g));
        float init_yaw   = 0.0f;  /* yaw由磁力计收敛 */

        float cr = cosf(init_roll * 0.5f),  sr = sinf(init_roll * 0.5f);
        float cp = cosf(init_pitch * 0.5f), sp = sinf(init_pitch * 0.5f);
        float cy = cosf(init_yaw * 0.5f),   sy = sinf(init_yaw * 0.5f);

        data.QW = cr * cp * cy + sr * sp * sy;
        data.QX = sr * cp * cy - cr * sp * sy;
        data.QY = cr * sp * cy + sr * cp * sy;
        data.QZ = cr * cp * sy - sr * sp * cy;

        uart2_printf("[MT] Init quat: W=%.3f X=%.3f Y=%.3f Z=%.3f\r\n",
                     data.QW, data.QX, data.QY, data.QZ);
    }

    /* ---------- 5. AK09911C 磁力计初始化 ---------- */
    {
        uint8_t ret = AK09911C_Init(&mag_dev, &hi2c1);
        if (ret == 0) {
            /* 100Hz连续模式 + 增强滤波 */
            AK09911C_SetMode(&mag_dev, AK09911C_MODE_CONT4);
            HAL_Delay(20);  /* 等首个测量完成 */

            /* 验证 CNTL2 是否设置成功 */
            uint8_t cntl2 = AK09911C_ReadRegByte(&mag_dev, AK09911C_REG_CNTL2);
            uint8_t st1   = AK09911C_ReadRegByte(&mag_dev, AK09911C_REG_ST1);
            uart2_printf("[MT] AK09911C CNTL2=0x%02X ST1=0x%02X\r\n", cntl2, st1);

            if (cntl2 != AK09911C_MODE_CONT4) {
                uart2_printf("[MT] WARNING: CNTL2 mismatch! Retry...\r\n");
                AK09911C_SetMode(&mag_dev, AK09911C_MODE_CONT4);
                HAL_Delay(20);
                cntl2 = AK09911C_ReadRegByte(&mag_dev, AK09911C_REG_CNTL2);
                uart2_printf("[MT] AK09911C CNTL2 retry=0x%02X\r\n", cntl2);
            }

            AK09911C_EnableFilter(&mag_dev, 1);
            AK09911C_SetFilterCoeff(&mag_dev, 8);
            mag_available = 1;
            uart2_printf("[MT] AK09911C ready (skip hard-iron cal)\r\n");
        } else {
            mag_available = 0;
            uart2_printf("[MT] AK09911C not found (ret=%d), yaw drift-only\r\n", ret);
        }
    }

    /* 初始化运行时 beta (从全局变量读取) */
    beta = BETA_STATIC;

    initialized = 1;
    uart2_printf("[MT] === Motion Tracker Ready ===\r\n");
}

/* ==================== 周期更新 ==================== */
__attribute__((section(".itcm"))) void motion_tracker_update(void)
{
    if (!initialized) return;

    /* DWT 高精度计时 (240MHz 周期计数, 分辨率 ~4.17ns) */
    uint32_t now = DWT->CYCCNT;
    uint32_t diff = now - last_dwt_cnt;  /* 32-bit 自动处理回绕 */
    float dt = (float)diff / (float)SystemCoreClock;
    if (last_dwt_cnt == 0 || dt > 0.1f || dt < 0.001f) dt = 0.02f;
    last_dwt_cnt = now;

    /* ---- 第二步: 读取 ICM20602 六轴 ---- */
    uint8_t raw[14];
    ICM_ReadAll(raw);
    int16_t ax_raw = (int16_t)(((uint16_t)raw[0]  << 8) | raw[1]);
    int16_t ay_raw = (int16_t)(((uint16_t)raw[2]  << 8) | raw[3]);
    int16_t az_raw = (int16_t)(((uint16_t)raw[4]  << 8) | raw[5]);
    int16_t temp_raw = (int16_t)(((uint16_t)raw[6]  << 8) | raw[7]);
    int16_t gx_raw = (int16_t)(((uint16_t)raw[8]  << 8) | raw[9]);
    int16_t gy_raw = (int16_t)(((uint16_t)raw[10] << 8) | raw[11]);
    int16_t gz_raw = (int16_t)(((uint16_t)raw[12] << 8) | raw[13]);

    /* 保存原始ADC供诊断 */
    data.ICM_ax_raw = ax_raw;
    data.ICM_ay_raw = ay_raw;
    data.ICM_az_raw = az_raw;
    data.ICM_gx_raw = gx_raw;
    data.ICM_gy_raw = gy_raw;
    data.ICM_gz_raw = gz_raw;

    /* 温度 */
    data.T = (float)temp_raw / TEMP_LSB + TEMP_OFFSET;

    /* 加速度计 (去零偏 + 缩放校准) */
    float ax_g = ((float)ax_raw / ACCEL_LSB_PER_G - accel_bias_cal[0]) * accel_scale_cal[0];
    float ay_g = ((float)ay_raw / ACCEL_LSB_PER_G - accel_bias_cal[1]) * accel_scale_cal[1];
    float az_g = ((float)az_raw / ACCEL_LSB_PER_G - accel_bias_cal[2]) * accel_scale_cal[2];

    /* SPI 毛刺检测: 全零/异常读数的 acc 模长远离 1g, 跳过 LPF 更新 */
    float acc_raw_mag = sqrtf(ax_g * ax_g + ay_g * ay_g + az_g * az_g);
    int acc_valid = (fabsf(acc_raw_mag - 1.0f) < 0.8f);

    if (acc_valid) {
        if (data.C == 0) {
            accel_filtered[0] = ax_g;
            accel_filtered[1] = ay_g;
            accel_filtered[2] = (fabsf(az_g - 1.0f) < 0.5f) ? az_g : 1.0f;
        } else {
            accel_filtered[0] += acc_alpha * (ax_g - accel_filtered[0]);
            accel_filtered[1] += acc_alpha * (ay_g - accel_filtered[1]);
            accel_filtered[2] += acc_alpha * (az_g - accel_filtered[2]);
        }
    }
    /* glitch 帧保持上一帧滤波值不变 */
    data.AX = accel_filtered[0];
    data.AY = accel_filtered[1];
    data.AZ = accel_filtered[2];

    /* 陀螺仪 (去零偏, 过滤异常值, glitch 帧保持上一帧) */
    float gx_dps, gy_dps, gz_dps;
    if (acc_valid) {
        gx_dps = (float)gx_raw / GYRO_LSB_PER_DPS - gyro_offset_cal[0];
        gy_dps = (float)gy_raw / GYRO_LSB_PER_DPS - gyro_offset_cal[1];
        gz_dps = (float)gz_raw / GYRO_LSB_PER_DPS - gyro_offset_cal[2];
        if (gx_raw > 32700 || gx_raw < -32700) gx_dps = 0;
        if (gy_raw > 32700 || gy_raw < -32700) gy_dps = 0;
        if (gz_raw > 32700 || gz_raw < -32700) gz_dps = 0;

        /* 陀螺仪低通滤波 (GYRO_ALPHA 可调) */
        if (data.C == 0) {
            gyro_filtered[0] = gx_dps;
            gyro_filtered[1] = gy_dps;
            gyro_filtered[2] = gz_dps;
        } else {
            gyro_filtered[0] += GYRO_ALPHA * (gx_dps - gyro_filtered[0]);
            gyro_filtered[1] += GYRO_ALPHA * (gy_dps - gyro_filtered[1]);
            gyro_filtered[2] += GYRO_ALPHA * (gz_dps - gyro_filtered[2]);
        }
        data.GX = gyro_filtered[0]; data.GY = gyro_filtered[1]; data.GZ = gyro_filtered[2];
    } else {
        gx_dps = data.GX; gy_dps = data.GY; gz_dps = data.GZ;
    }

    /* 转为弧度制 */
    float gx = gx_dps * DEG_TO_RAD;
    float gy = gy_dps * DEG_TO_RAD;
    float gz = gz_dps * DEG_TO_RAD;

    /* ---- 第三步: 读取 AK09911C 磁力计 ---- */
    float mx = 0.0f, my = 0.0f, mz = 0.0f;
    data.mag_ok  = 0;
    data.mag_st2 = 0;
    data.MX_raw  = 0; data.MY_raw = 0; data.MZ_raw = 0;
    if (mag_available) {
        int16_t rx, ry, rz;
        if (AK09911C_ReadRawData(&mag_dev, &rx, &ry, &rz) == 0) {
            data.MX_raw = rx; data.MY_raw = ry; data.MZ_raw = rz;
            data.mag_st2 = AK09911C_ReadRegByte(&mag_dev, AK09911C_REG_ST2);

            /* 手册要求: HOFL 溢出则丢弃本帧磁力计数据 */
            if (data.mag_st2 & 0x08) {
                data.mag_ok = 0;
            } else {
                if (mag_calibrated) {
                    mx = (rx - mag_hard_iron[0]) * 0.15f;
                    my = (ry - mag_hard_iron[1]) * 0.15f;
                    mz = (rz - mag_hard_iron[2]) * 0.15f;
                } else {
                    mx = rx * 0.15f;
                    my = ry * 0.15f;
                    mz = rz * 0.15f;
                }
                data.MX = mx; data.MY = my; data.MZ = mz;
                data.mag_ok = 1;
            }
        } else {
            mx = data.MX; my = data.MY; mz = data.MZ;
        }
    }

    /* ---- 第四步: Madgwick 姿态解算 (自适应 beta & acc LPF) ----
     *  beta:  gyro≈0→0.04, gyro=30→0.15, gyro>100→0.25
     *  alpha: gyro≈0→0.20, gyro=30→0.50, gyro>100→0.70
     */
    {
        float gyro_act = fabsf(data.GX) + fabsf(data.GY) + fabsf(data.GZ);
        beta = BETA_STATIC + (BETA_MOTION - BETA_STATIC)
               * (gyro_act / (gyro_act + 30.0f));
        acc_alpha = 0.2f + 0.5f * (gyro_act / (gyro_act + 30.0f));
    }

    MadgwickUpdate(gx, gy, gz, data.AX, data.AY, data.AZ, dt);

    /* ---- 第四步续: 磁力计 Yaw 修正（直接旋转四元数, 避免被欧拉角计算覆盖） ---- */
    if (data.mag_ok && !(mx == 0.0f && my == 0.0f && mz == 0.0f)) {
        /* 从当前四元数临时提取 Roll/Pitch/Yaw (弧度) */
        float t_sinR = 2.0f * (data.QW * data.QX + data.QY * data.QZ);
        float t_cosR = 1.0f - 2.0f * (data.QX * data.QX + data.QY * data.QY);
        float tmp_R = atan2f(t_sinR, t_cosR);

        float t_sinP = 2.0f * (data.QW * data.QY - data.QZ * data.QX);
        if (t_sinP > 1.0f) t_sinP = 1.0f;
        if (t_sinP < -1.0f) t_sinP = -1.0f;
        float tmp_P = asinf(t_sinP);

        float t_sinY = 2.0f * (data.QW * data.QZ + data.QX * data.QY);
        float t_cosY = 1.0f - 2.0f * (data.QY * data.QY + data.QZ * data.QZ);
        float tmp_Y = atan2f(t_sinY, t_cosY) * RAD_TO_DEG;

        /* 倾斜补偿后的磁力计 Yaw */
        float by = my * cosf(tmp_R) + mz * sinf(tmp_R);
        float bx = mx * cosf(tmp_P) + my * sinf(tmp_P) * sinf(tmp_R) - mz * sinf(tmp_P) * cosf(tmp_R);
        float mag_yaw = -atan2f(by, bx) * RAD_TO_DEG;

        if (mag_yaw > 180.0f) mag_yaw -= 360.0f;
        if (mag_yaw < -180.0f) mag_yaw += 360.0f;

        /* 应用 ZERO! 原点: 磁航向差 = 绝对磁航向 - ZERO!原点
         * → 表示"当前方向相对 ZERO! 方向的偏移"
         */
        float mag_yaw_comp = mag_yaw - yaw_origin;
        if (mag_yaw_comp > 180.0f) mag_yaw_comp -= 360.0f;
        if (mag_yaw_comp < -180.0f) mag_yaw_comp += 360.0f;

        float dyaw;
        if (!yaw_from_mag_init) {
            dyaw = mag_yaw_comp - tmp_Y;
            yaw_from_mag_init = 1;
            uart2_printf("[MAG] First lock: mag=%.1f(org=%.1f) curr_Y=%.1f dyaw=%.1f\r\n",
                         mag_yaw_comp, yaw_origin, tmp_Y, dyaw);
        } else {
            dyaw = mag_yaw_comp - tmp_Y;
            /* 连续磁修正速度: 陀螺越大速率越高, 平滑过渡无抖动
             *   t = gyro / (gyro + 10): 0dps→0, 10dps→0.5, 40dps→0.8
             */
            float gyro_act = fabsf(data.GX) + fabsf(data.GY) + fabsf(data.GZ);
            float t = gyro_act / (gyro_act + 10.0f);
            float mag_rate = MAG_YAW_RATE_STILL
                           + (MAG_YAW_RATE_MOVE - MAG_YAW_RATE_STILL) * t;
            dyaw *= mag_rate;
        }

        if (dyaw > 180.0f) dyaw -= 360.0f;
        if (dyaw < -180.0f) dyaw += 360.0f;

        /* 用 dyaw 旋转四元数 (绕 Z 轴): q_new = q_rot(dyaw) * q */
        if (fabsf(dyaw) > 0.001f) {
            float half = dyaw * 0.5f * DEG_TO_RAD;
            float c = cosf(half), s = sinf(half);
            float nw = c * data.QW - s * data.QZ;
            float nx = c * data.QX - s * data.QY;
            float ny = c * data.QY + s * data.QX;
            float nz = c * data.QZ + s * data.QW;
            float rn = invSqrt(nw * nw + nx * nx + ny * ny + nz * nz);
            data.QW = nw * rn;
            data.QX = nx * rn;
            data.QY = ny * rn;
            data.QZ = nz * rn;
        }
        data.mag_yaw = mag_yaw;
    }

    /* ---- 第五步: 四元数 → 取航向角 Yaw ---- */
    {
        float sinY = 2.0f * (data.QW * data.QZ + data.QX * data.QY);
        float cosY = 1.0f - 2.0f * (data.QY * data.QY + data.QZ * data.QZ);
        data.Y = atan2f(sinY, cosY) * RAD_TO_DEG;
    }

    /* ---- 第六步: 运动检测（双向消抖） ---- */
    {
        static uint8_t moving_cnt = 0;

        /* 用低通滤波后的加速度做运动检测, 滤除 SPI 偶尔的读错毛刺 */
        float raw_ax = data.AX;
        float raw_ay = data.AY;
        float raw_az = data.AZ;
        float acc_mag  = sqrtf(raw_ax * raw_ax + raw_ay * raw_ay + raw_az * raw_az);
        float acc_diff = fabsf(acc_mag - 1.0f);
        float gyro_max = fabsf(data.GX);
        if (fabsf(data.GY) > gyro_max) gyro_max = fabsf(data.GY);
        if (fabsf(data.GZ) > gyro_max) gyro_max = fabsf(data.GZ);

        /* 阈值: 0.05g 加速度偏差 或 1.5dps 角速度 -> 运动 */
        if (acc_diff > MOTION_ACC_TH || gyro_max > MOTION_GYRO_TH) {
            moving_cnt++;
            if (moving_cnt >= MOTION_CNT_TH) {
                motion_state    = 1;
                motion_idle_cnt = 0;
            }
            /* 已经是运动状态时, 每个运动帧都重置 idle 计数, 防止过早切回静止 */
            if (motion_state == 1) {
                motion_idle_cnt = 0;
            }
        } else {
            moving_cnt = 0;
            motion_idle_cnt++;
            if (motion_idle_cnt > MOTION_IDLE_MAX) motion_state = 0;
        }
        data.is_still = (motion_state == 0) ? 1 : 0;
    }

    /* ---- 第六步续: Yaw 自适应滤波 + 在线陀螺零偏估计 ----
     *  motion_state=0 (静止): alpha=0 → yaw 完全锁死, 零抖动
     *  motion_state=1 (运动): 按陀螺活动度连续跟踪
     *    slow 3dps → 0.50 | fast 30dps → 0.92
     */
    {
        if (!yaw_stable_init) {
            yaw_stable = data.Y;
            yaw_stable_init = 1;
        }

        float alpha = 0.0f;
        if (motion_state) {
            float gyro_act = fabsf(data.GX) + fabsf(data.GY) + fabsf(data.GZ);
            alpha = gyro_act / (gyro_act + 3.0f);
            if (alpha > 0.92f) alpha = 0.92f;
        }

        yaw_stable += alpha * (data.Y - yaw_stable);
        data.Y = yaw_stable;

        /* 在线陀螺 Z 零偏跟踪: 用加速度计判定静止(不受陀螺零偏影响),
         * 静止期间持续 EMA 跟踪原始陀螺 Z 均值并立即回馈到 gyro_offset_cal[2],
         * 使静止时 data.GZ→0, yaw 不再因零偏漂移 (即使磁力计失效).
         * 注意: 不能再用 motion_state 判定静止, 否则零偏>阈值会误判运动、
         *       导致本块永不运行, 零偏永远得不到修正(循环依赖).
         * gmax<3dps 用于排除真实旋转; 静止零偏通常 <2dps. */
        {
            float gz_raw_dps = (float)gz_raw / GYRO_LSB_PER_DPS;
            float gmax = fabsf(data.GX);
            if (fabsf(data.GY) > gmax) gmax = fabsf(data.GY);
            if (fabsf(data.GZ) > gmax) gmax = fabsf(data.GZ);
            float acc_mag = sqrtf(data.AX*data.AX + data.AY*data.AY + data.AZ*data.AZ);

            if (fabsf(acc_mag - 1.0f) < MOTION_ACC_TH && gmax < 3.0f) {
                gyro_z_stationary_sum += gz_raw_dps;
                gyro_z_stationary_cnt++;
                if (gyro_z_stationary_cnt >= 25) {   /* ~0.5s@50Hz 收敛 */
                    float live_bias = gyro_z_stationary_sum / (float)gyro_z_stationary_cnt;
                    gyro_offset_cal[2] += 0.2f * (live_bias - gyro_offset_cal[2]);
                    gyro_z_stationary_sum = 0.0f;
                    gyro_z_stationary_cnt = 0;
                }
            } else {
                gyro_z_stationary_sum = 0.0f;
                gyro_z_stationary_cnt = 0;
            }
        }
        data.gyro_bias_z = gyro_offset_cal[2];
    }

    /* ==================== 第七步: 纯惯导位置解算 (v2) ====================
     *  原理: 加速度(体坐标) → 四元数旋转 → 世界坐标 → LPF → 减偏置
     *        → 积分→速度(ZUPT) → 积分→位置
     *
     *  v2 改进 (2026-09-26):
     *   1. 无速度泄漏 — 运动时纯积分, 匀速运动速度不衰减
     *   2. 偏置 EMA 永不重置 — 静止时持续更新, 运动时冻结(保留上次值)
     *   3. 长时间静止 (>2s) 位置缓慢回零, 抑制温漂累积
     */
    {
        /* ---- ① 世界坐标系加速度 (m/s²) ---- */
        float qw=data.QW, qx=data.QX, qy=data.QY, qz=data.QZ;
        float rxx = 1-2*(qy*qy+qz*qz), rxy = 2*(qx*qy-qw*qz), rxz = 2*(qx*qz+qw*qy);
        float ryx = 2*(qx*qy+qw*qz),   ryy = 1-2*(qx*qx+qz*qz), ryz = 2*(qy*qz-qw*qx);

        /* 原始加速度 (g→m/s²), 不用LPF过的, 避免相位滞后 */
        float ax_m = ax_g * GRAVITY;
        float ay_m = ay_g * GRAVITY;
        float az_m = az_g * GRAVITY;

        /* 旋转到世界系: 重力自动到Z轴, X/Y即线加速度 */
        float ax_w = rxx*ax_m + rxy*ay_m + rxz*az_m;
        float ay_w = ryx*ax_m + ryy*ay_m + ryz*az_m;
        if (!acc_valid) { ax_w = 0; ay_w = 0; }

        /* ---- ② 世界系加速度 LPF (自适应滤波) ----
         *  按水平加速度强度连续调节 AWF:
         *    acc≈0   → AWF=0.1 (静止/匀速, 充分滤波)
         *    acc≈3   → AWF=0.4 (正常加减速)
         *    acc>10  → AWF≈0.6 (快速运动, 不削峰)
         */
        float acc_horiz = sqrtf(ax_w*ax_w + ay_w*ay_w);
        float AWF = 0.1f + 0.6f * (acc_horiz / (acc_horiz + 3.0f));
        static float ax_w_lpf=0, ay_w_lpf=0;
        static uint8_t aw_init=0;
        if (!aw_init) { ax_w_lpf=ax_w; ay_w_lpf=ay_w; aw_init=1; }
        ax_w_lpf += AWF * (ax_w - ax_w_lpf);
        ay_w_lpf += AWF * (ay_w - ay_w_lpf);

        /* ---- ③ 静止时在线估计世界系加速度零偏 (EMA) ----
         *  v2: 永不重置! 静止时持续更新, 运动时自动冻结
         *  alpha=0.02 → ~1s 收敛到 63%, ~3s 收敛到 95%
         */
        static float acc_bias_x=0, acc_bias_y=0;
        static uint8_t bias_inited=0;
        const float BIAS_EMA_A = 0.02f;
        if (!motion_state && acc_valid) {
            if (!bias_inited) {
                acc_bias_x = ax_w_lpf;
                acc_bias_y = ay_w_lpf;
                bias_inited = 1;
            } else {
                acc_bias_x += BIAS_EMA_A * (ax_w_lpf - acc_bias_x);
                acc_bias_y += BIAS_EMA_A * (ay_w_lpf - acc_bias_y);
            }
        }
        /* motion_state=1: 偏置冻结 (不进入上面的 if 块, 保留上次值) */

        /* ---- ④ 速度积分 + ZUPT ----
         *  静止: 速度直接归零
         *  运动: 纯积分, 无泄漏 (匀速运动速度不衰减)
         */
        if (motion_state) {
            float ax_c = ax_w_lpf - acc_bias_x;
            float ay_c = ay_w_lpf - acc_bias_y;
            imu_vel_x += ax_c * dt;
            imu_vel_y += ay_c * dt;
        } else {
            imu_vel_x = 0; imu_vel_y = 0;
        }
        data.KVX = imu_vel_x;
        data.KVY = imu_vel_y;

        /* ---- ⑤ 位置积分 + 静止回零 ----
         *  运动时: 标准二次积分
         *  静止 >2s (>100帧@50Hz): 缓慢回零, 消除温漂累积
         */
        {
            static uint16_t still_frames = 0;
            if (motion_state) {
                still_frames = 0;
                float ax_c = ax_w_lpf - acc_bias_x;
                float ay_c = ay_w_lpf - acc_bias_y;
                imu_pos_x += imu_vel_x * dt + 0.5f * ax_c * dt * dt;
                imu_pos_y += imu_vel_y * dt + 0.5f * ay_c * dt * dt;
            } else {
                if (still_frames < 65535) still_frames++;
                if (still_frames > 100) {  /* >2s 静止开始缓慢回零 */
                    imu_pos_x *= 0.9995f;
                    imu_pos_y *= 0.9995f;
                    if (fabsf(imu_pos_x) < 1e-5f) imu_pos_x = 0;
                    if (fabsf(imu_pos_y) < 1e-5f) imu_pos_y = 0;
                }
            }
        }
        data.KX = imu_pos_x;
        data.KY = imu_pos_y;
        data.DX = imu_pos_x;
        data.DY = imu_pos_y;

        /* ============ EKF 多源融合 (轮式里程计 + IMU yaw) ============ */
        {
            if (!kf_inited) kf_reset(imu_pos_x, imu_pos_y, data.Y*DEG_TO_RAD);
            ekf_predict(dt, data.GZ*DEG_TO_RAD);
            { float h[5]={0,0,0,0,1.0f}; ekf_update_scalar(data.Y*DEG_TO_RAD, h, 0.03f*0.03f); }
            if (kf_obs_valid) {
                float cy=cosf(kf_yaw), sy=sinf(kf_yaw);
                float h0[5]={0,0, cy, sy, -kf_vx*sy+kf_vy*cy};
                float h1[5]={0,0,-sy, cy, -kf_vx*cy-kf_vy*sy};
                if (!motion_state) { kf_obs_vb=0; kf_obs_wb=0; }
                float a_imu_h = sqrtf((ax_w_lpf-acc_bias_x)*(ax_w_lpf-acc_bias_x)+
                                      (ay_w_lpf-acc_bias_y)*(ay_w_lpf-acc_bias_y));
                static float pv=0, pw=0;
                float dv = hypotf(kf_obs_vb-pv, kf_obs_wb-pw);
                float Rv = 0.02f + 0.8f*fmaxf(0.0f, dv - a_imu_h*dt - 1.2f);
                pv=kf_obs_vb; pw=kf_obs_wb;
                float Rst = motion_state ? Rv : 1e-4f;
                ekf_update_scalar(kf_obs_vb, h0, Rst);
                ekf_update_scalar(kf_obs_wb, h1, Rst);
            }
            data.KX = kf_x;   data.KY = kf_y;
            data.DX = kf_x;   data.DY = kf_y;
            data.KVX = kf_vx; data.KVY = kf_vy;
            data.Y = kf_yaw*RAD_TO_DEG;
        }
    }

    data.C++;
}

/* ==================== 接口函数 ==================== */
const motion_data_t* motion_tracker_get_data(void)
{
    return &data;
}

void motion_tracker_reset_attitude(void)
{
    /* 重置四元数 (roll/pitch/yaw = 0) */
    data.QW = 1.0f;
    data.QX = 0.0f;
    data.QY = 0.0f;
    data.QZ = 0.0f;

    /* 复位 yaw 滤波与 EKF 航向, 使 Y 输出真正归零 (只改四元数无效, 见 update 末尾 Y 由 kf_yaw 决定) */
    yaw_stable      = 0.0f;
    yaw_stable_init = 0;
    if (kf_inited) {
        kf_yaw    = 0.0f;
        kfP[24]   = 0.35f * 0.35f;  /* 重给 yaw 状态一个初始不确定度 */
    }

    /* 用零倾角(roll=0,pitch=0)计算当前磁航向, 存为原点
     * 下一帧的磁修正: dyaw = (mag_yaw - yaw_origin) - curr_Y
     * 板子没动 → mag_yaw ≈ yaw_origin → dyaw=0 → yaw保持0°
     * 旋转后   → mag_yaw - yaw_origin = 旋转角 → yaw=旋转角
     */
    {
        float mx = data.MX;
        float my = data.MY;
        float mag_yaw_zero = -atan2f(my, mx) * RAD_TO_DEG;
        if (mag_yaw_zero > 180.0f) mag_yaw_zero -= 360.0f;
        if (mag_yaw_zero < -180.0f) mag_yaw_zero += 360.0f;
        yaw_origin = mag_yaw_zero;
    }

    /* 让下一帧磁力计做首次锁 (用新原点) */
    yaw_from_mag_init = 0;

    uart2_printf("[MT] Attitude zeroed (roll=0 pitch=0 yaw=0) yaw_origin=%.1f\r\n",
                 yaw_origin);
}

void motion_tracker_reset_position(void)
{
    data.DX = 0.0f; data.DY = 0.0f; data.DZ = 0.0f;
    imu_pos_x = 0.0f; imu_pos_y = 0.0f;
    imu_vel_x = 0.0f; imu_vel_y = 0.0f;
    data.KX = 0.0f; data.KY = 0.0f;
    data.KVX = 0.0f; data.KVY = 0.0f;
    if (kf_inited) kf_reset(0.0f, 0.0f, data.Y*DEG_TO_RAD);
}

void motion_tracker_reset_kf(void)
{
    motion_tracker_reset_position();
}

__attribute__((section(".itcm"))) void motion_tracker_feed_odom(float vx_body, float vy_body, float wz_body, int odom_valid)
{
    /* 存入 EKF 车体速度观测; odom 掉线时去掉对应观测, 由 IMU yaw 主导 */
    kf_obs_vb = vx_body;
    kf_obs_wb = vy_body;
    kf_obs_valid = odom_valid ? 1 : 0;
    (void)wz_body;
}

void motion_tracker_calibrate_mag(void)
{
    if (!mag_available) {
        uart2_printf("[CAL] Mag not available\r\n");
        return;
    }
    uart2_printf("[CAL] Rotate device in ALL directions...\r\n");
    int16_t min_x = 32767, max_x = -32768;
    int16_t min_y = 32767, max_y = -32768;
    int16_t min_z = 32767, max_z = -32768;
    int cal_cnt = 0;
    uint32_t cal_start = HAL_GetTick();
    uint32_t last_dot  = cal_start;
    while (HAL_GetTick() - cal_start < 8000) {
        int16_t rx, ry, rz;
        if (AK09911C_ReadRawData(&mag_dev, &rx, &ry, &rz) == 0) {
            if (rx < min_x) min_x = rx;
            if (rx > max_x) max_x = rx;
            if (ry < min_y) min_y = ry;
            if (ry > max_y) max_y = ry;
            if (rz < min_z) min_z = rz;
            if (rz > max_z) max_z = rz;
            cal_cnt++;
        }
        /* 每秒打个点, 告诉你还在跑 */
        if (HAL_GetTick() - last_dot >= 1000) {
            uart2_printf(".");
            last_dot = HAL_GetTick();
        }
        HAL_Delay(5);
    }
    uart2_printf("\r\n");
    mag_hard_iron[0] = (min_x + max_x) / 2.0f;
    mag_hard_iron[1] = (min_y + max_y) / 2.0f;
    mag_hard_iron[2] = (min_z + max_z) / 2.0f;
    mag_calibrated = 1;
    uart2_printf("[CAL] Done: %d samples\r\n", cal_cnt);
    uart2_printf("[CAL] Offset=(%.0f,%.0f,%.0f) Range: X[%d,%d] Y[%d,%d] Z[%d,%d]\r\n",
                 mag_hard_iron[0], mag_hard_iron[1], mag_hard_iron[2],
                 min_x, max_x, min_y, max_y, min_z, max_z);
    uart2_printf("[CAL] Yaw error should be < 1 deg now!\r\n");

    /* 通知主循环: VOFA+ 3D 立方体闪烁 3 秒 */
    mag_calib_feedback = 1;
}

void motion_tracker_recalibrate_gyro(void)
{
    uart2_printf("[CAL] Gyro recalib: KEEP STILL ~1s...\r\n");

    /* 串口消息会阻塞主循环, 先发完 */
    HAL_Delay(100);

    double sum_gx = 0.0, sum_gy = 0.0, sum_gz = 0.0;
    int cnt = 0;
    for (int i = 0; i < 200; i++) {
        uint8_t raw[14];
        ICM_ReadAll(raw);
        float gx = (float)(int16_t)(((uint16_t)raw[8]  << 8) | raw[9])  / GYRO_LSB_PER_DPS;
        float gy = (float)(int16_t)(((uint16_t)raw[10] << 8) | raw[11]) / GYRO_LSB_PER_DPS;
        float gz = (float)(int16_t)(((uint16_t)raw[12] << 8) | raw[13]) / GYRO_LSB_PER_DPS;
        if (fabsf(gx) < 5.0f && fabsf(gy) < 5.0f && fabsf(gz) < 5.0f) {
            sum_gx += gx; sum_gy += gy; sum_gz += gz;
            cnt++;
        }
        HAL_Delay(5);
    }
    if (cnt > 50) {
        gyro_offset_cal[0] = (float)(sum_gx / cnt);
        gyro_offset_cal[1] = (float)(sum_gy / cnt);
        gyro_offset_cal[2] = (float)(sum_gz / cnt);
        uart2_printf("[CAL] New gyro bias: X=%.3f Y=%.3f Z=%.3f dps (%d ok)\r\n",
                     gyro_offset_cal[0], gyro_offset_cal[1], gyro_offset_cal[2], cnt);
    } else {
        uart2_printf("[CAL] FAIL: too few valid gyro samples\r\n");
    }
}

/* =================================================================
 *  motion_tracker_start_calibration — 启动六面校准准备
 *
 *  VOFA+ 触发方式:
 *    CALIB!   → 调用此函数, 初始化校准状态
 *    ZUP!     → 采集 Z朝上  姿态 (pose 0)
 *    ZDOWN!   → 采集 Z朝下  姿态 (pose 1)
 *    XUP!     → 采集 X朝上  姿态 (pose 2)
 *    XDOWN!   → 采集 X朝下  姿态 (pose 3)
 *    YUP!     → 采集 Y朝上  姿态 (pose 4)
 *    YDOWN!   → 采集 Y朝下  姿态 (pose 5)
 *
 *  每采集一个姿态, 检查是否6个都齐了, 自动计算并输出结果.
 * ================================================================= */

/* 校准状态机变量 (static, 仅在 ENABLE_CALIBRATION=1 时使用) */
#if ENABLE_CALIBRATION
static uint8_t calib_active    = 0;        /* 1=校准进行中 */
static float   calib_means[6][3];          /* 6个姿态的均值 */
static uint8_t calib_captured[6];           /* 各姿态是否已采集 */

/* 静态函数: 6个姿态全部采集完成后计算 bias/scale */
static void calib_compute_and_report(void)
{
    /* ---- 加速度 bias 和 scale ----
     *  bias_axis = (pos + neg) / 2
     *  scale_axis = 2 / (pos - neg)
     *  其中 pos = 轴朝上时的读数, neg = 轴朝下时的读数
     */
    /* Z 轴: poses[0]=Z-up, poses[1]=Z-down */
    {
        float a_up  = calib_means[0][2];  /* Z-up: az */
        float a_dn  = calib_means[1][2];  /* Z-down: az */
        accel_bias_cal[2]  = (a_up + a_dn) * 0.5f;
        accel_scale_cal[2] = 2.0f / (a_up - a_dn);
    }
    /* X 轴: poses[2]=X-up, poses[3]=X-down */
    {
        float a_up  = calib_means[2][0];  /* X-up: ax */
        float a_dn  = calib_means[3][0];  /* X-down: ax */
        accel_bias_cal[0]  = (a_up + a_dn) * 0.5f;
        accel_scale_cal[0] = 2.0f / (a_up - a_dn);
    }
    /* Y 轴: poses[4]=Y-up, poses[5]=Y-down */
    {
        float a_up  = calib_means[4][1];  /* Y-up: ay */
        float a_dn  = calib_means[5][1];  /* Y-down: ay */
        accel_bias_cal[1]  = (a_up + a_dn) * 0.5f;
        accel_scale_cal[1] = 2.0f / (a_up - a_dn);
    }

    uart2_printf("\r\n===========================================\r\n");
    uart2_printf("  ACCEL CALIBRATION RESULT\r\n");
    uart2_printf("===========================================\r\n");
    uart2_printf("ACCEL_BIAS_X    %.4f\r\n", accel_bias_cal[0]);
    uart2_printf("ACCEL_BIAS_Y    %.4f\r\n", accel_bias_cal[1]);
    uart2_printf("ACCEL_BIAS_Z    %.4f\r\n", accel_bias_cal[2]);
    uart2_printf("ACCEL_SCALE_X   %.4f\r\n", accel_scale_cal[0]);
    uart2_printf("ACCEL_SCALE_Y   %.4f\r\n", accel_scale_cal[1]);
    uart2_printf("ACCEL_SCALE_Z   %.4f\r\n", accel_scale_cal[2]);

    /* ---- 陀螺仪零偏 (500 帧静止采集) ---- */
    uart2_printf("\r\n=== GYRO BIAS CALIBRATION ===\r\n");
    uart2_printf("KEEP BOARD COMPLETELY STILL...\r\n");
    HAL_Delay(500);

    {
        double sum_gx = 0.0, sum_gy = 0.0, sum_gz = 0.0;
        int valid_cnt = 0;
        for (int j = 0; j < 150; j++) {
            uint8_t raw[14];
            ICM_ReadAll(raw);
            float gx = (float)(int16_t)(((uint16_t)raw[8]  << 8) | raw[9])  / GYRO_LSB_PER_DPS;
            float gy = (float)(int16_t)(((uint16_t)raw[10] << 8) | raw[11]) / GYRO_LSB_PER_DPS;
            float gz = (float)(int16_t)(((uint16_t)raw[12] << 8) | raw[13]) / GYRO_LSB_PER_DPS;
            if (fabsf(gx) < 10.0f && fabsf(gy) < 10.0f && fabsf(gz) < 10.0f) {
                sum_gx += gx; sum_gy += gy; sum_gz += gz;
                valid_cnt++;
            }
            HAL_Delay(5);
        }
        if (valid_cnt > 100) {
            gyro_offset_cal[0] = (float)(sum_gx / valid_cnt);
            gyro_offset_cal[1] = (float)(sum_gy / valid_cnt);
            gyro_offset_cal[2] = (float)(sum_gz / valid_cnt);
            uart2_printf("GYRO_BIAS_X    %.4f\r\n", gyro_offset_cal[0]);
            uart2_printf("GYRO_BIAS_Y    %.4f\r\n", gyro_offset_cal[1]);
            uart2_printf("GYRO_BIAS_Z    %.4f\r\n", gyro_offset_cal[2]);
        } else {
            uart2_printf("GYRO CALIB FAIL: too few valid samples (%d)\r\n", valid_cnt);
        }
    }

    /* ---- 输出固化模板 ---- */
    uart2_printf("\r\n=== COPY THESE TO HEADER MACROS ===\r\n");
    uart2_printf("#define ACCEL_BIAS_X    %.4ff\r\n", accel_bias_cal[0]);
    uart2_printf("#define ACCEL_BIAS_Y    %.4ff\r\n", accel_bias_cal[1]);
    uart2_printf("#define ACCEL_BIAS_Z    %.4ff\r\n", accel_bias_cal[2]);
    uart2_printf("#define ACCEL_SCALE_X   %.4ff\r\n", accel_scale_cal[0]);
    uart2_printf("#define ACCEL_SCALE_Y   %.4ff\r\n", accel_scale_cal[1]);
    uart2_printf("#define ACCEL_SCALE_Z   %.4ff\r\n", accel_scale_cal[2]);
    uart2_printf("#define GYRO_BIAS_X     %.4ff\r\n", gyro_offset_cal[0]);
    uart2_printf("#define GYRO_BIAS_Y     %.4ff\r\n", gyro_offset_cal[1]);
    uart2_printf("#define GYRO_BIAS_Z     %.4ff\r\n", gyro_offset_cal[2]);

    /* ---- 校准质量评估: 用采集到的6个姿态检查校正后的误差 ---- */
    {
        float max_err = 0.0f;
        int worst_pose = 0;
        const char *pose_label[6] = {"Z-up","Z-dn","X-up","X-dn","Y-up","Y-dn"};
        /* 每个姿态的理想值: Z-up=(0,0,+1), Z-dn=(0,0,-1), X-up=(+1,0,0), ... */
        float ideal[6][3] = {
            { 0.0f,  0.0f,  1.0f},
            { 0.0f,  0.0f, -1.0f},
            { 1.0f,  0.0f,  0.0f},
            {-1.0f,  0.0f,  0.0f},
            { 0.0f,  1.0f,  0.0f},
            { 0.0f, -1.0f,  0.0f}
        };

        uart2_printf("\r\n=== CALIBRATION QUALITY CHECK ===\r\n");
        for (int i = 0; i < 6; i++) {
            /* 将原始均值应用校准参数 */
            float cx = (calib_means[i][0] - accel_bias_cal[0]) * accel_scale_cal[0];
            float cy = (calib_means[i][1] - accel_bias_cal[1]) * accel_scale_cal[1];
            float cz = (calib_means[i][2] - accel_bias_cal[2]) * accel_scale_cal[2];
            /* 各轴误差 */
            float ex = fabsf(cx - ideal[i][0]);
            float ey = fabsf(cy - ideal[i][1]);
            float ez = fabsf(cz - ideal[i][2]);
            float err = ex + ey + ez;  /* 总误差 */
            uart2_printf("  %5s: corrected=(%+.4f,%+.4f,%+.4f) err=%.4f\r\n",
                         pose_label[i], cx, cy, cz, err);
            if (err > max_err) { max_err = err; worst_pose = i; }
        }
        uart2_printf("------------------------------\r\n");
        uart2_printf("  Max error: %.4f g  (pose %s)\r\n", max_err, pose_label[worst_pose]);
        if (max_err < 0.05f) {
            uart2_printf("  GRADE: EXCELLENT \r\n");
        } else if (max_err < 0.15f) {
            uart2_printf("  GRADE: GOOD \r\n");
        } else {
            uart2_printf("  GRADE: POOR - redo calibration carefully\r\n");
        }
    }

    uart2_printf("=== CALIBRATION DONE ===\r\n");

    calib_feedback_pose = 6;    /* 触发 VOFA+ 校准完成闪烁效果 */
    calib_active        = 0;
    calib_is_active     = 0;
}
#endif /* ENABLE_CALIBRATION */

/* ---------- 公开接口 ---------- */
void motion_tracker_start_calibration(void)
{
#if ENABLE_CALIBRATION
    int i;
    for (i = 0; i < 6; i++) {
        calib_captured[i] = 0;
    }
    calib_active    = 1;
    calib_is_active = 1;

    uart2_printf("\r\n===========================================\r\n");
    uart2_printf("  ACCEL 6-FACE CALIBRATION START\r\n");
    uart2_printf("  Hold board in a pose, then send POSE!\r\n");
    uart2_printf("  Auto-detects which axis is up/down.\r\n");
    uart2_printf("  Repeat for %d unique poses (all 6 axis dirs).\r\n", 6);
    uart2_printf("===========================================\r\n");
#else
    uart2_printf("[MT] Calibration disabled (ENABLE_CALIBRATION=0)\r\n");
#endif
}

/* 自动识别姿态并采集: 采样后找 g 值最大的轴, 自动归入 Z/X/Y 正/负 */
void motion_tracker_capture_auto_pose(void)
{
#if ENABLE_CALIBRATION
    if (!calib_active) {
        uart2_printf("[CAL] Not started. Send CALIB! first.\r\n");
        return;
    }

    uart2_printf("\r\n[CAPTURE] Sampling %d frames...\r\n", CALIB_SAMPLES);

    /* 采集 CALIB_SAMPLES 帧取均值 */
    double sum[3] = {0.0, 0.0, 0.0};
    int cnt = 0;
    for (int j = 0; j < CALIB_SAMPLES; j++) {
        uint8_t raw[14];
        ICM_ReadAll(raw);
        float x = (float)(int16_t)(((uint16_t)raw[0] << 8) | raw[1]) / ACCEL_LSB_PER_G;
        float y = (float)(int16_t)(((uint16_t)raw[2] << 8) | raw[3]) / ACCEL_LSB_PER_G;
        float z = (float)(int16_t)(((uint16_t)raw[4] << 8) | raw[5]) / ACCEL_LSB_PER_G;
        sum[0] += x; sum[1] += y; sum[2] += z;
        cnt++;
        HAL_Delay(CALIB_DELAY_MS);
    }
    float ax = (float)(sum[0] / cnt);
    float ay = (float)(sum[1] / cnt);
    float az = (float)(sum[2] / cnt);

    /* 诊断: 如果三轴全为零, SPI 可能断了 */
    if (fabsf(ax) < 0.001f && fabsf(ay) < 0.001f && fabsf(az) < 0.001f) {
        uart2_printf("       [ERR] Accelerometer reads ZERO! SPI may be disconnected.\r\n");
        uart2_printf("       Power cycle the board to reset the sensor.\r\n");
        return;
    }

    /* ---- 自动识别: 找最接近 ±1g 的轴 ----
     *  原始值有零偏, 不能用"绝对值最大"判据 (否则大零偏轴会误判).
     *  改用"abs(|value| - 1.0) 最小" — 重力轴读数最接近 1g,
     *  零偏轴离 1g 远, 区分度好.
     */
    float scores[3] = { fabsf(fabsf(ax) - 1.0f),
                         fabsf(fabsf(ay) - 1.0f),
                         fabsf(fabsf(az) - 1.0f) };
    uint8_t axis = 0;  /* 0=X, 1=Y, 2=Z */
    if (scores[1] < scores[axis]) axis = 1;
    if (scores[2] < scores[axis]) axis = 2;

    uint8_t pose_idx;
    const char *label;
    if (axis == 2) {
        pose_idx = (az > 0) ? 0 : 1;   /* 0=Z-up, 1=Z-down */
        label = (az > 0) ? "Z-up" : "Z-down";
    } else if (axis == 0) {
        pose_idx = (ax > 0) ? 2 : 3;   /* 2=X-up, 3=X-down */
        label = (ax > 0) ? "X-up" : "X-down";
    } else {
        pose_idx = (ay > 0) ? 4 : 5;   /* 4=Y-up, 5=Y-down */
        label = (ay > 0) ? "Y-up" : "Y-down";
    }

    /* 模长检查: mag 必须接近 1g (±0.3), 否则板子没静止/方向不对 */
    float mag = sqrtf(ax*ax + ay*ay + az*az);
    if (fabsf(mag - 1.0f) > 0.3f) {
        uart2_printf("       REJECTED: mag=%.4f (not ~1g, board tilted or moving)\r\n", mag);
        uart2_printf("       Keep the board perfectly still & axis-up/down.\r\n");
        return;
    }

    /* 主轴占比检查: 重力轴必须 >> 另两轴 (确保摆正了) */
    float val_axis, val_cross1, val_cross2;
    if (axis == 0) { val_axis=fabsf(ax); val_cross1=fabsf(ay); val_cross2=fabsf(az); }
    else if (axis == 1) { val_axis=fabsf(ay); val_cross1=fabsf(ax); val_cross2=fabsf(az); }
    else { val_axis=fabsf(az); val_cross1=fabsf(ax); val_cross2=fabsf(ay); }
    float cross_max = (val_cross1 > val_cross2) ? val_cross1 : val_cross2;
    if (val_axis < 2.5f * cross_max) {
        uart2_printf("       REJECTED: %s not clean (%.3f vs %.3f on other axes)\r\n",
                     label, val_axis, cross_max);
        uart2_printf("       Align the axis more precisely vertical/horizontal.\r\n");
        return;
    }

    /* 检查这个姿态是否已经采过了 */
    if (calib_captured[pose_idx]) {
        uart2_printf("       Auto-detected: %s (already captured, skip)\r\n", label);
        return;
    }

    calib_means[pose_idx][0] = ax;
    calib_means[pose_idx][1] = ay;
    calib_means[pose_idx][2] = az;
    calib_captured[pose_idx] = 1;

    uart2_printf("       Detected: %s | X=%.4f Y=%.4f Z=%.4f |mag=%.4f\r\n",
                 label, ax, ay, az, mag);
    uart2_printf("       [OK] %s captured! (%d/6)\r\n", label,
                 (int)(calib_captured[0]+calib_captured[1]+calib_captured[2]+
                       calib_captured[3]+calib_captured[4]+calib_captured[5]));

    /* VOFA+ 可视反馈 */
    calib_feedback_pose = (int8_t)pose_idx;

    /* 检查是否6个都齐了 */
    int all_done = 1;
    for (int i = 0; i < 6; i++) {
        if (!calib_captured[i]) { all_done = 0; break; }
    }
    if (all_done) {
        uart2_printf("\r\nAll 6 poses captured. Computing results...\r\n");
        calib_compute_and_report();
    } else {
        int remaining = 0;
        for (int i = 0; i < 6; i++) { if (!calib_captured[i]) remaining++; }
        uart2_printf("       Remaining: %d poses. Rotate board to a different axis.\r\n", remaining);
    }
#else
    uart2_printf("[MT] Calibration disabled (ENABLE_CALIBRATION=0)\r\n");
#endif
}