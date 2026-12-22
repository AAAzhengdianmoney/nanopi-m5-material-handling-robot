#ifndef __ENCODER_H__
#define __ENCODER_H__

#include "n32g45x.h"

/* AS5047P磁编码器 via SPI1
 * 网表连接:
 *   AS5047P CSn  -> PB0 (软件CS)
 *   AS5047P CLK  -> PA5 (SPI1_SCK)
 *   AS5047P MISO -> PA6 (SPI1_MISO)
 *   AS5047P MOSI -> PA7 (SPI1_MOSI)
 *
 * SPI协议: 16位帧, Mode 1 (CPOL=0, CPHA=1)
 *   Bit 15: PARC (偶校验, 基于低15位)
 *   Bit 14: R/W  (1=读, 0=写)
 *   Bit 13-0: ADDR (寄存器地址)
 *
 * 角度读取: 两帧机制
 *   帧1: 发送读命令(地址0x3FFF=ANGLECOM)
 *   帧2: 发送NOP(0xC000), 同时接收角度数据
 */

#define ENCODER_SPI             SPI1
#define ENCODER_SPI_CLK         RCC_APB2_PERIPH_SPI1

#define ENCODER_SPI_GPIO        GPIOA
#define ENCODER_SPI_GPIO_CLK    RCC_APB2_PERIPH_GPIOA
#define ENCODER_PIN_SCK         GPIO_PIN_5
#define ENCODER_PIN_MISO        GPIO_PIN_6
#define ENCODER_PIN_MOSI        GPIO_PIN_7

#define ENCODER_CS_GPIO         GPIOB
#define ENCODER_CS_GPIO_CLK     RCC_APB2_PERIPH_GPIOB
#define ENCODER_PIN_CS          GPIO_PIN_0

/* AS5047P: 14位分辨率 (0-16383 = 0-360度) */
#define ENCODER_RESOLUTION       16384
#define ENCODER_SAMPLE_PERIOD_S  0.01f   /* 10ms = 100Hz */

/* AS5047P寄存器地址 */
#define AS5047P_REG_ANGLECOM     0x3FFF  /* 角度(带DAEC补偿) */
#define AS5047P_REG_ANGLEUNC     0x3FFE  /* 角度(无补偿) */
#define AS5047P_REG_ERRFL        0x0001  /* 错误标志寄存器 */
#define AS5047P_REG_NOP          0x0000  /* NOP */

/* AS5047P命令帧构造: R/W=1(读), 带偶校验
 * 注意: 偶校验函数 AS5047_Parity 是 encoder.c 中的static函数,
 *       此宏仅供 encoder.c 内部使用, 其他文件不要调用 */


void Encoder_Init(void);
uint16_t Encoder_ReadAngle(void);
int16_t  Encoder_GetRPM(void);
void     Encoder_Reset(void);

/* 累计角度和圈数查询 */
uint16_t Encoder_GetCurrentAngle(void);
int32_t  Encoder_GetTotalAngle(void);  /* 累计角度(编码器计数) */
int16_t  Encoder_GetRevolutions(void);
uint8_t  Encoder_GetErrorFlag(void);   /* SPI通信错误标志 */

#endif /* __ENCODER_H__ */
