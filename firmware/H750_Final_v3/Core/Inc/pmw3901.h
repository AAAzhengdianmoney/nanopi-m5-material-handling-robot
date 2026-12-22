#ifndef __PMW3901_H
#define __PMW3901_H

#include <stdint.h>
#include <stdbool.h>

/* ---- 调试开关 ---- */
#define PMW3901_DEBUG 1
#if PMW3901_DEBUG
void debug_printf(const char *fmt, ...);
#define pmw_debug(fmt, ...) debug_printf(fmt, ##__VA_ARGS__)
#else
#define pmw_debug(fmt, ...)
#endif

/* PMW3901 原始delta（由motion_tracker更新，OLED显示读取） */
extern volatile int16_t  pmw3901_raw_dx;
extern volatile int16_t  pmw3901_raw_dy;
extern volatile uint8_t  pmw3901_squal;
extern volatile uint16_t pmw3901_shutter;

/* PMW3901 诊断：原始burst读出的12字节 */
extern volatile uint8_t  pmw3901_burst_raw[12];

/* PMW3901 光流数据 */
typedef struct {
    int16_t delta_x;        /* X轴位移 (原始计数) */
    int16_t delta_y;        /* Y轴位移 (原始计数) */
    uint8_t motion;         /* 运动检测标志位 */
    uint8_t squal;          /* 表面质量 (0-255, 越大越好) */
    uint8_t raw_data_sum;   /* 原始数据总和 */
    uint8_t max_raw;        /* 最大原始数据 */
    uint8_t min_raw;        /* 最小原始数据 */
    uint16_t shutter;       /* 快门速度 (us) */
    uint8_t who_am_i;       /* 芯片ID (应为0x49) */
} pmw3901_data_t;

/* ---- 初始化与数据读取 ---- */
uint8_t pmw3901_init(void);
void   pmw3901_read_motion(pmw3901_data_t *data);
void   pmw3901_read_motion_count(int16_t *deltaX, int16_t *deltaY);

/* ---- 帧捕获（摄像头模式） ---- */
void   pmw3901_enable_frame_buffer(void);
void   pmw3901_read_frame_buffer(char *FBuffer);

/* ---- LED 控制 ---- */
void   pmw3901_set_led(bool ledOn);

/* ---- 便捷获取 ---- */
uint8_t  pmw3901_get_product_id(void);
uint8_t  pmw3901_get_squal(void);
uint16_t pmw3901_get_shutter(void);

#endif /* __PMW3901_H */