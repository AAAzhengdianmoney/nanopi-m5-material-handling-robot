/**
 * PMW3901 光流传感器驱动
 * SPI4 (PE2=SCK, PE5=MISO, PE6=MOSI, PE4=CS), MODE3, 1.3125MHz
 * 对齐 STM32_PMW3901_Driver 参考驱动：2字节帧格式逐寄存器读写
 */
#include "pmw3901.h"
#include "main.h"
#include <string.h>

extern SPI_HandleTypeDef hspi4;
extern uint32_t SystemCoreClock;  /* HCLK = 120MHz (240MHz / 2) */

/* ==================== 寄存器地址 ==================== */
#define PMW3901_REG_PRODUCT_ID      0x00
#define PMW3901_REG_REVISION_ID     0x01
#define PMW3901_REG_MOTION          0x02
#define PMW3901_REG_DELTA_XL        0x03
#define PMW3901_REG_DELTA_XH        0x04
#define PMW3901_REG_DELTA_YL        0x05
#define PMW3901_REG_DELTA_YH        0x06
#define PMW3901_REG_SQUAL           0x07
#define PMW3901_REG_RAW_DATA_SUM    0x08
#define PMW3901_REG_MAX_RAW         0x09
#define PMW3901_REG_MIN_RAW         0x0A
#define PMW3901_REG_SHUTTER_L       0x0B
#define PMW3901_REG_SHUTTER_H       0x0C
#define PMW3901_REG_INV_PRODUCT_ID  0x5F

#define PMW3901_CHIP_ID             0x49
#define PMW3901_CHIP_ID_INVERSE     0xB6

#define PMW3901_SPI_TIMEOUT         100
#define PMW3901_FRAME_TIMEOUT       10000

static void DWT_Init(void)
{
    if (!(CoreDebug->DEMCR & CoreDebug_DEMCR_TRCENA_Msk))
        CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    if (!(DWT->CTRL & DWT_CTRL_CYCCNTENA_Msk))
        DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
}

/* ==================== 静态变量 ==================== */
static uint8_t initialized = 0;
static uint8_t pmw_product_id = 0;

/* ==================== 全局变量 ==================== */
volatile uint8_t  pmw3901_burst_raw[12] = {0};
volatile uint16_t pmw3901_shutter = 0;

/* ==================== CS / SPI ==================== */
static inline void PMW3901_CS_Select(void)   { HAL_GPIO_WritePin(PMW3901_CS_GPIO_Port, PMW3901_CS_Pin, GPIO_PIN_RESET); }
static inline void PMW3901_CS_Deselect(void) { HAL_GPIO_WritePin(PMW3901_CS_GPIO_Port, PMW3901_CS_Pin, GPIO_PIN_SET); }

/* PMW3901 2字节帧：奇数=地址(bit7:1写/0读), 偶数=数据，必须单次 TransmissionReceive */
static void PMW3901_WriteReg(uint8_t reg, uint8_t val)
{
    uint8_t tx[2] = {reg | 0x80u, val};
    uint8_t rx[2];

    PMW3901_CS_Select();
    HAL_SPI_TransmitReceive(&hspi4, tx, rx, 2, PMW3901_SPI_TIMEOUT);
    PMW3901_CS_Deselect();
}

static uint8_t PMW3901_ReadReg(uint8_t reg)
{
    uint8_t tx[2] = {reg & 0x7Fu, 0x00};
    uint8_t rx[2];

    PMW3901_CS_Select();
    HAL_SPI_TransmitReceive(&hspi4, tx, rx, 2, PMW3901_SPI_TIMEOUT);
    PMW3901_CS_Deselect();

    return rx[1];
}

/* ==================== 性能优化寄存器 ==================== */
static void PMW3901_InitRegisters(void)
{
    pmw_debug("PMW: InitRegisters\r\n");

    PMW3901_WriteReg(0x7F, 0x00);
    PMW3901_WriteReg(0x61, 0xAD);
    PMW3901_WriteReg(0x7F, 0x03);
    PMW3901_WriteReg(0x40, 0x00);
    PMW3901_WriteReg(0x7F, 0x05);
    PMW3901_WriteReg(0x41, 0xB3);
    PMW3901_WriteReg(0x43, 0xF1);
    PMW3901_WriteReg(0x45, 0x14);
    PMW3901_WriteReg(0x5B, 0x32);
    PMW3901_WriteReg(0x5F, 0x34);
    PMW3901_WriteReg(0x7B, 0x08);
    PMW3901_WriteReg(0x7F, 0x06);
    PMW3901_WriteReg(0x44, 0x1B);
    PMW3901_WriteReg(0x40, 0xBF);
    PMW3901_WriteReg(0x4E, 0x3F);
    PMW3901_WriteReg(0x7F, 0x08);
    PMW3901_WriteReg(0x65, 0x20);
    PMW3901_WriteReg(0x6A, 0x18);
    PMW3901_WriteReg(0x7F, 0x09);
    PMW3901_WriteReg(0x4F, 0xAF);
    PMW3901_WriteReg(0x5F, 0x40);
    PMW3901_WriteReg(0x48, 0x80);
    PMW3901_WriteReg(0x49, 0x80);
    PMW3901_WriteReg(0x57, 0x77);
    PMW3901_WriteReg(0x60, 0x78);
    PMW3901_WriteReg(0x61, 0x78);
    PMW3901_WriteReg(0x62, 0x08);
    PMW3901_WriteReg(0x63, 0x50);
    PMW3901_WriteReg(0x7F, 0x0A);
    PMW3901_WriteReg(0x45, 0x60);
    PMW3901_WriteReg(0x7F, 0x00);
    PMW3901_WriteReg(0x4D, 0x11);
    PMW3901_WriteReg(0x55, 0x80);
    PMW3901_WriteReg(0x74, 0x1F);
    PMW3901_WriteReg(0x75, 0x1F);
    PMW3901_WriteReg(0x4A, 0x78);
    PMW3901_WriteReg(0x4B, 0x78);
    PMW3901_WriteReg(0x44, 0x08);
    PMW3901_WriteReg(0x45, 0x50);
    PMW3901_WriteReg(0x64, 0xFF);
    PMW3901_WriteReg(0x65, 0x1F);
    PMW3901_WriteReg(0x7F, 0x14);
    PMW3901_WriteReg(0x65, 0x60);
    PMW3901_WriteReg(0x66, 0x08);
    PMW3901_WriteReg(0x63, 0x78);
    PMW3901_WriteReg(0x7F, 0x15);
    PMW3901_WriteReg(0x48, 0x58);
    PMW3901_WriteReg(0x7F, 0x07);
    PMW3901_WriteReg(0x41, 0x0D);
    PMW3901_WriteReg(0x43, 0x14);
    PMW3901_WriteReg(0x4B, 0x0E);
    PMW3901_WriteReg(0x45, 0x0F);
    PMW3901_WriteReg(0x44, 0x42);
    PMW3901_WriteReg(0x4C, 0x80);
    PMW3901_WriteReg(0x7F, 0x10);
    PMW3901_WriteReg(0x5B, 0x02);
    PMW3901_WriteReg(0x7F, 0x07);
    PMW3901_WriteReg(0x40, 0x41);
    PMW3901_WriteReg(0x70, 0x00);
    HAL_Delay(100);
    PMW3901_WriteReg(0x32, 0x44);
    PMW3901_WriteReg(0x7F, 0x07);
    PMW3901_WriteReg(0x40, 0x40);
    PMW3901_WriteReg(0x7F, 0x06);
    PMW3901_WriteReg(0x62, 0xF0);
    PMW3901_WriteReg(0x63, 0x00);
    PMW3901_WriteReg(0x7F, 0x0D);
    PMW3901_WriteReg(0x48, 0xC0);
    PMW3901_WriteReg(0x6F, 0xD5);
    PMW3901_WriteReg(0x7F, 0x00);
    PMW3901_WriteReg(0x5B, 0xA0);
    PMW3901_WriteReg(0x4E, 0xA8);
    PMW3901_WriteReg(0x5A, 0x50);
    PMW3901_WriteReg(0x40, 0x80);

    pmw_debug("PMW: InitRegisters done\r\n");
}

/* ==================== 初始化 ==================== */
uint8_t pmw3901_init(void)
{
    pmw_debug("PMW: Init\r\n");

    DWT_Init();

    /* CS 唤醒 */
    PMW3901_CS_Deselect();
    HAL_Delay(1);
    PMW3901_CS_Select();
    HAL_Delay(1);
    PMW3901_CS_Deselect();
    HAL_Delay(1);

    /* 软复位 */
    PMW3901_WriteReg(0x3A, 0x5A);
    HAL_Delay(5);

    /* 验证 ID */
    pmw_product_id = PMW3901_ReadReg(PMW3901_REG_PRODUCT_ID);
    uint8_t inv_id  = PMW3901_ReadReg(PMW3901_REG_INV_PRODUCT_ID);
    pmw_debug("PMW: ChipId=0x%02X, InvId=0x%02X\r\n", pmw_product_id, inv_id);

    if (pmw_product_id != PMW3901_CHIP_ID || inv_id != PMW3901_CHIP_ID_INVERSE)
    {
        pmw_debug("PMW: Init failed - PMW3901 not found\r\n");
        initialized = 0;
        return 1;
    }

    /* 清空运动寄存器 */
    PMW3901_ReadReg(0x02);
    PMW3901_ReadReg(0x03);
    PMW3901_ReadReg(0x04);
    PMW3901_ReadReg(0x05);
    PMW3901_ReadReg(0x06);
    HAL_Delay(1);

    PMW3901_InitRegisters();

    initialized = 1;
    pmw_debug("PMW: Init done\r\n");
    return 0;
}

/* ==================== 运动数据读取 ==================== */
/* 单次 CS 周期内连续 Burst 读取 11 个寄存器 (22 字节帧)，避免 CS 抖动导致数据错位 */
void pmw3901_read_motion(pmw3901_data_t *data)
{
    if (!initialized || data == NULL) return;

    /* 11 个寄存器 × 2 字节帧: [Addr, Dummy], CS 全程拉低 */
    uint8_t tx[22] = {
        0x02, 0x00,  /* Motion */
        0x03, 0x00,  /* Delta_X_L */
        0x04, 0x00,  /* Delta_X_H */
        0x05, 0x00,  /* Delta_Y_L */
        0x06, 0x00,  /* Delta_Y_H */
        0x07, 0x00,  /* SQUAL */
        0x08, 0x00,  /* Raw Data Sum */
        0x09, 0x00,  /* Max Raw */
        0x0A, 0x00,  /* Min Raw */
        0x0B, 0x00,  /* Shutter_L */
        0x0C, 0x00,  /* Shutter_H */
    };
    uint8_t rx[22] = {0};

    PMW3901_CS_Select();
    HAL_SPI_TransmitReceive(&hspi4, tx, rx, 22, PMW3901_SPI_TIMEOUT);
    PMW3901_CS_Deselect();

    /* 提取数据字节 (奇数索引: 每帧的第二个字节) */
    data->motion       = rx[1];
    uint8_t dx_l       = rx[3];
    uint8_t dx_h       = rx[5];
    uint8_t dy_l       = rx[7];
    uint8_t dy_h       = rx[9];
    data->squal        = rx[11];
    data->raw_data_sum = rx[13];
    data->max_raw      = rx[15];
    data->min_raw      = rx[17];
    uint8_t shut_l     = rx[19];
    uint8_t shut_h     = rx[21];

    /* PMW3901 运动标志位: bit7(MOTION) = 1 表示已检测到运动 */
    if (!(data->motion & 0x80)) {
        data->delta_x = 0;
        data->delta_y = 0;
    } else {
        data->delta_x = (int16_t)(((uint16_t)dx_h << 8) | (uint16_t)dx_l);
        data->delta_y = (int16_t)(((uint16_t)dy_h << 8) | (uint16_t)dy_l);
    }

    /* 注: 死区和限幅已上移至 motion_tracker 层统一管理 */

    data->shutter  = (uint16_t)(((uint16_t)shut_h << 8) | (uint16_t)shut_l);
    data->who_am_i = pmw_product_id;

    /* 填充 burst_raw 供诊断输出 */
    pmw3901_burst_raw[0]  = data->motion;
    pmw3901_burst_raw[1]  = dx_l;
    pmw3901_burst_raw[2]  = dx_h;
    pmw3901_burst_raw[3]  = dy_l;
    pmw3901_burst_raw[4]  = dy_h;
    pmw3901_burst_raw[5]  = data->squal;
    pmw3901_burst_raw[6]  = data->raw_data_sum;
    pmw3901_burst_raw[7]  = data->max_raw;
    pmw3901_burst_raw[8]  = data->min_raw;
    pmw3901_burst_raw[9]  = shut_l;
    pmw3901_burst_raw[10] = shut_h;
    pmw3901_burst_raw[11] = 0;

    pmw3901_shutter = data->shutter;
}

/* ==================== 简化版运动读取 ==================== */
void pmw3901_read_motion_count(int16_t *deltaX, int16_t *deltaY)
{
    if (!initialized || deltaX == NULL || deltaY == NULL) return;

    /* 一次性 Burst: Motion + Delta_X + Delta_Y (5 寄存器 × 2 字节) */
    uint8_t tx[10] = {
        0x02, 0x00,  /* Motion */
        0x03, 0x00,  /* Delta_X_L */
        0x04, 0x00,  /* Delta_X_H */
        0x05, 0x00,  /* Delta_Y_L */
        0x06, 0x00,  /* Delta_Y_H */
    };
    uint8_t rx[10] = {0};

    PMW3901_CS_Select();
    HAL_SPI_TransmitReceive(&hspi4, tx, rx, 10, PMW3901_SPI_TIMEOUT);
    PMW3901_CS_Deselect();

    *deltaX = (int16_t)(((uint16_t)rx[5] << 8) | (uint16_t)rx[3]);
    *deltaY = (int16_t)(((uint16_t)rx[9] << 8) | (uint16_t)rx[7]);
}

/* ==================== 帧捕获（摄像头模式） ==================== */
void pmw3901_enable_frame_buffer(void)
{
    if (!initialized) return;

    pmw_debug("PMW: EnableFrameBuffer\r\n");

    PMW3901_WriteReg(0x7F, 0x07);
    PMW3901_WriteReg(0x41, 0x1D);
    PMW3901_WriteReg(0x4C, 0x00);
    PMW3901_WriteReg(0x7F, 0x08);
    PMW3901_WriteReg(0x6A, 0x38);
    PMW3901_WriteReg(0x7F, 0x00);
    PMW3901_WriteReg(0x55, 0x04);
    PMW3901_WriteReg(0x40, 0x80);
    PMW3901_WriteReg(0x4D, 0x11);
    PMW3901_WriteReg(0x70, 0x00);
    PMW3901_WriteReg(0x58, 0xFF);

    uint8_t temp, check;
    uint32_t tout = 0;
    do {
        temp = PMW3901_ReadReg(0x58);
        check = temp >> 6;
        if (++tout > PMW3901_FRAME_TIMEOUT) { pmw_debug("PMW: FrameBuffer enable timeout\r\n"); return; }
    } while (check == 0x03);
}

void pmw3901_read_frame_buffer(char *FBuffer)
{
    if (!initialized || FBuffer == NULL) return;

    int count = 0;
    uint8_t a, b, hold, pixel;
    uint8_t mask = 0x0C;
    uint32_t tout;

    for (int ii = 0; ii < 1225; ii++)
    {
        tout = 0;
        do {
            a = PMW3901_ReadReg(0x58);
            hold = a >> 6;
            if (++tout > PMW3901_FRAME_TIMEOUT) { pmw_debug("PMW: FrameBuffer read timeout\r\n"); return; }
        } while ((hold == 0x03) || (hold == 0x00));

        if (hold == 0x01)
        {
            b = PMW3901_ReadReg(0x58);
            pixel = a;
            pixel = pixel << 2;
            pixel += (b & mask);
            FBuffer[count++] = pixel;
        }
    }

    PMW3901_WriteReg(0x70, 0x00);
    PMW3901_WriteReg(0x58, 0xFF);

    uint8_t temp, check;
    tout = 0;
    do {
        temp = PMW3901_ReadReg(0x58);
        check = temp >> 6;
        if (++tout > PMW3901_FRAME_TIMEOUT) { pmw_debug("PMW: FrameBuffer read done timeout\r\n"); return; }
    } while (check == 0x03);
}

/* ==================== LED 控制 ==================== */
void pmw3901_set_led(bool ledOn)
{
    if (!initialized) return;

    HAL_Delay(200);
    PMW3901_WriteReg(0x7F, 0x14);
    PMW3901_WriteReg(0x6F, ledOn ? 0x1C : 0x00);
    PMW3901_WriteReg(0x7F, 0x00);
}

/* ==================== 便捷接口 ==================== */
uint8_t pmw3901_get_product_id(void) { return pmw_product_id; }

uint8_t pmw3901_get_squal(void)
{
    if (!initialized) return 0;
    return PMW3901_ReadReg(PMW3901_REG_SQUAL);
}

uint16_t pmw3901_get_shutter(void)
{
    return pmw3901_shutter;
}