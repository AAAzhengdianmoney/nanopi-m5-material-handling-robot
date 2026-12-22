#ifndef POSE_CONTROLLER_H
#define POSE_CONTROLLER_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

void pose_controller_init(void);
void pose_controller_update(void);

/* 设置目标位姿 */
void pose_ctrl_goto(float x, float y, float yaw_deg);

/* 急停/清除目标 */
void pose_ctrl_cancel(void);

/* 状态查询 */
int  pose_ctrl_is_done(void);
int  pose_ctrl_is_moving(void);
void pose_ctrl_get_debug(float *err_x, float *err_y, float *err_yaw,
                         float *vx_cmd, float *vy_cmd, float *w_cmd);

#ifdef __cplusplus
}
#endif

#endif