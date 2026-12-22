#include "pose_controller.h"
#include "motion_tracker.h"
#include "chassis_control.h"
#include "main.h"
#include <math.h>
#include <string.h>

extern void debug_printf(const char *fmt, ...);

/* ============ PID 参数 ============ */
#define POS_KP         1.2f     /* 位置 P */
#define POS_KI         0.05f    /* 位置 I (小积分消除稳态误差) */
#define POS_KD         0.15f    /* 位置 D (抑制超调) */
#define POS_I_MAX      0.6f     /* 位置积分限幅 (m/s) */

#define YAW_KP         2.5f     /* 航向 P */
#define YAW_KI         0.1f     /* 航向 I */
#define YAW_KD         0.3f     /* 航向 D */
#define YAW_I_MAX      1.0f     /* 航向积分限幅 (rad/s) */

/* ============ 运动约束 ============ */
#define MAX_SPEED      0.5f     /* 最大线速度 (m/s) */
#define MAX_OMEGA      2.0f     /* 最大角速度 (rad/s) */
#define SLOW_DIST      0.3f     /* 接近目标时减速起始距离 (m) */
#define SLOW_ANGLE     15.0f    /* 接近目标时减速起始角度 (deg) */
#define MIN_SPEED      0.03f    /* 最低线速度 (m/s), 低于此值停止 */
#define MIN_OMEGA      0.05f    /* 最低角速度 (rad/s) */

/* ============ 到达判定 ============ */
#define POS_TOLERANCE  0.03f    /* 位置容忍 (m) */
#define YAW_TOLERANCE  3.0f     /* 航向容忍 (deg) */
#define DONE_COUNT     15       /* 连续到达帧数 */

/* ============ 状态机 ============ */
enum { ST_IDLE, ST_MOVING, ST_DONE };

static uint8_t  g_ctrl_state = ST_IDLE;
static float    g_target_x, g_target_y, g_target_yaw;
static uint16_t g_done_cnt;

/* PID 积分项 */
static float g_i_pos_x, g_i_pos_y, g_i_yaw;
static float g_last_err_x, g_last_err_y, g_last_err_yaw;

/* 调试输出 */
static float g_dbg_err_x, g_dbg_err_y, g_dbg_err_yaw;
static float g_dbg_vx, g_dbg_vy, g_dbg_w;

__attribute__((section(".itcm"))) static float angle_diff(float target, float current) {
    float d = target - current;
    while (d >  180.0f) d -= 360.0f;
    while (d < -180.0f) d += 360.0f;
    return d;
}

__attribute__((section(".itcm"))) static float limit(float v, float lim) {
    if (v >  lim) return  lim;
    if (v < -lim) return -lim;
    return v;
}

void pose_controller_init(void) {
    g_ctrl_state = ST_IDLE;
    g_done_cnt = 0;
    g_i_pos_x = 0; g_i_pos_y = 0; g_i_yaw = 0;
    g_last_err_x = 0; g_last_err_y = 0; g_last_err_yaw = 0;
}

__attribute__((section(".itcm"))) void pose_ctrl_goto(float x, float y, float yaw_deg) {
    g_target_x = x;
    g_target_y = y;
    g_target_yaw = yaw_deg;
    g_ctrl_state = ST_MOVING;
    g_done_cnt = 0;
    g_i_pos_x = 0; g_i_pos_y = 0; g_i_yaw = 0;
    g_last_err_x = 0; g_last_err_y = 0; g_last_err_yaw = 0;
}

void pose_ctrl_cancel(void) {
    g_ctrl_state = ST_IDLE;
    chassis_stop();
}

int pose_ctrl_is_done(void)  { return g_ctrl_state == ST_DONE; }
int pose_ctrl_is_moving(void) { return g_ctrl_state == ST_MOVING; }

void pose_ctrl_get_debug(float *err_x, float *err_y, float *err_yaw,
                         float *vx_cmd, float *vy_cmd, float *w_cmd) {
    if (err_x)   *err_x   = g_dbg_err_x;
    if (err_y)   *err_y   = g_dbg_err_y;
    if (err_yaw) *err_yaw = g_dbg_err_yaw;
    if (vx_cmd)  *vx_cmd  = g_dbg_vx;
    if (vy_cmd)  *vy_cmd  = g_dbg_vy;
    if (w_cmd)   *w_cmd   = g_dbg_w;
}

__attribute__((section(".itcm"))) void pose_controller_update(void) {
    if (g_ctrl_state != ST_MOVING) return;

    const motion_data_t *d = motion_tracker_get_data();
    float cur_x = d->KX, cur_y = d->KY, cur_yaw = d->Y;

    /* ---- 计算误差 ---- */
    float err_x = g_target_x - cur_x;
    float err_y = g_target_y - cur_y;
    float err_yaw = angle_diff(g_target_yaw, cur_yaw);
    float dist = sqrtf(err_x * err_x + err_y * err_y);

    /* ---- 到达判定 ---- */
    if (dist < POS_TOLERANCE && fabsf(err_yaw) < YAW_TOLERANCE) {
        if (++g_done_cnt >= DONE_COUNT) {
            chassis_stop();
            g_ctrl_state = ST_DONE;
            g_dbg_err_x = 0; g_dbg_err_y = 0; g_dbg_err_yaw = 0;
            g_dbg_vx = 0; g_dbg_vy = 0; g_dbg_w = 0;
            return;
        }
    } else {
        g_done_cnt = 0;
    }

    /* ---- 速度目标 (世界系) ----
     *  方向: 指向目标点
     *  大小: PID + 距离比例减速
     */
    float K_slow = dist < SLOW_DIST ? (dist / SLOW_DIST) : 1.0f;  /* 靠近减速 */
    K_slow = K_slow < 0.15f ? 0.15f : K_slow;  /* 最慢 15% */

    /* PID: 位置 → 速度 */
    g_i_pos_x += POS_KI * err_x;
    g_i_pos_y += POS_KI * err_y;
    g_i_pos_x = limit(g_i_pos_x, POS_I_MAX);
    g_i_pos_y = limit(g_i_pos_y, POS_I_MAX);

    float spd_x = POS_KP * err_x + g_i_pos_x + POS_KD * (err_x - g_last_err_x);
    float spd_y = POS_KP * err_y + g_i_pos_y + POS_KD * (err_y - g_last_err_y);
    g_last_err_x = err_x; g_last_err_y = err_y;

    float spd = sqrtf(spd_x * spd_x + spd_y * spd_y);
    float spd_max = MAX_SPEED * K_slow;
    if (spd > spd_max) {
        float s = spd_max / spd;
        spd_x *= s; spd_y *= s;
    }

    /* ---- 角速度 ---- */
    float K_slow_yaw = fabsf(err_yaw) < SLOW_ANGLE ? (fabsf(err_yaw) / SLOW_ANGLE) : 1.0f;
    K_slow_yaw = K_slow_yaw < 0.15f ? 0.15f : K_slow_yaw;

    float err_yaw_rad = err_yaw * 0.0174533f;   /* 度 → 弧度, PID 用 */
    g_i_yaw += YAW_KI * err_yaw_rad;
    g_i_yaw = limit(g_i_yaw, YAW_I_MAX);

    float w = YAW_KP * err_yaw_rad + g_i_yaw + YAW_KD * (err_yaw_rad - g_last_err_yaw);
    g_last_err_yaw = err_yaw_rad;
    w = limit(w, MAX_OMEGA * K_slow_yaw);

    /* 最低速度阈值 — 太慢发指令没用 */
    if (fabsf(spd_x) < MIN_SPEED && fabsf(spd_y) < MIN_SPEED) {
        spd_x = spd_y = 0;
    }
    if (fabsf(w) < MIN_OMEGA) w = 0;

    /* ---- 下发底盘 (车身系) ----
     *  spd_x, spd_y 是世界系速度, 需要转到车身系
     *  vx_body =  spd_x * cos(yaw) + spd_y * sin(yaw)
     *  vy_body = -spd_x * sin(yaw) + spd_y * cos(yaw)
     */
    float cy = cosf(cur_yaw * 0.0174533f);
    float sy = sinf(cur_yaw * 0.0174533f);
    float vx_b =  spd_x * cy + spd_y * sy;
    float vy_b = -spd_x * sy + spd_y * cy;

    chassis_set_velocity(vx_b * 1000.0f, vy_b * 1000.0f, w);  /* m/s → mm/s */

    {
        static uint32_t last_pp = 0;
        uint32_t now = HAL_GetTick();
        if ((int32_t)(now - last_pp) >= 500) {
            last_pp = now;
            debug_printf("[POSE] err=(%.3f,%.3f,%.1f) v=(%.0f,%.0f,%.2f) pos=(%.3f,%.3f)\r\n",
                         err_x, err_y, err_yaw, vx_b * 1000.0f, vy_b * 1000.0f, w, cur_x, cur_y);
        }
    }

    g_dbg_err_x = err_x; g_dbg_err_y = err_y; g_dbg_err_yaw = err_yaw;
    g_dbg_vx = spd_x; g_dbg_vy = spd_y; g_dbg_w = w;
}