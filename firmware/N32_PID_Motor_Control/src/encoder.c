#include "encoder.h"

static uint16_t last_angle = 0;
static int32_t  total_angle = 0;   /* 累计角度（编码器计数，带方向） */
static int16_t  revolutions = 0;   /* 累计圈数 */
static uint16_t current_angle = 0; /* 当前单圈角度 (0-16383) */
static uint8_t  error_flag = 0;    /* 编码器SPI通信错误标志 */

/* ========== 偶校验计算 ==========
 * 计算16位数低15位的偶校验位 (even parity)
 * 偶校验定义: 数据位 + 校验位中, 1的总数为偶数
 *   - 低15位有偶数个1 -> 校验位 = 0
 *   - 低15位有奇数个1 -> 校验位 = 1
 * 返回: 校验位值 (0或1)
 */
static uint16_t AS5047_Parity(uint16_t data)
{
    uint16_t x = data & 0x7FFF;  /* 只算低15位 */
    x ^= x >> 8;
    x ^= x >> 4;
    x ^= x >> 2;
    x ^= x >> 1;
    return x & 1;  /* 偶数个1->0, 奇数个1->1 */
}

/* ========== 验证接收数据的偶校验 ==========
 * 返回: 1 = 校验通过, 0 = 校验失败
 */
static uint8_t AS5047_VerifyParity(uint16_t data)
{
    uint16_t x = data;  /* 全部16位一起算 */
    x ^= x >> 8;
    x ^= x >> 4;
    x ^= x >> 2;
    x ^= x >> 1;
    return (x & 1) ? 0 : 1;  /* 偶数个1 -> 通过 */
}

/* ========== SPI 16位传输 ========== */
static uint16_t SPI_Transfer16(uint16_t data)
{
    while (SPI_I2S_GetStatus(ENCODER_SPI, SPI_I2S_TE_FLAG) == RESET)
        ;
    SPI_I2S_TransmitData(ENCODER_SPI, data);
    while (SPI_I2S_GetStatus(ENCODER_SPI, SPI_I2S_RNE_FLAG) == RESET)
        ;
    return SPI_I2S_ReceiveData(ENCODER_SPI);
}

static void Encoder_CS_Low(void)
{
    ENCODER_CS_GPIO->PBC = ENCODER_PIN_CS;
}

static void Encoder_CS_High(void)
{
    ENCODER_CS_GPIO->PBSC = ENCODER_PIN_CS;
}

/* ========== 编码器初始化 ========== */
void Encoder_Init(void)
{
    GPIO_InitType GPIO_InitStructure;
    SPI_InitType  SPI_InitStructure;

    RCC_EnableAPB2PeriphClk(ENCODER_SPI_CLK | ENCODER_SPI_GPIO_CLK
                            | ENCODER_CS_GPIO_CLK | RCC_APB2_PERIPH_AFIO, ENABLE);

    /* SPI1 SCK (PA5) 和 MOSI (PA7) 复用推挽 */
    GPIO_InitStruct(&GPIO_InitStructure);
    GPIO_InitStructure.Pin        = ENCODER_PIN_SCK | ENCODER_PIN_MOSI;
    GPIO_InitStructure.GPIO_Mode  = GPIO_Mode_AF_PP;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_InitPeripheral(ENCODER_SPI_GPIO, &GPIO_InitStructure);

    /* SPI1 MISO (PA6) 浮空输入
     * AS5047P MISO是推挽输出, 不需要上下拉 */
    GPIO_InitStructure.Pin       = ENCODER_PIN_MISO;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IN_FLOATING;
    GPIO_InitPeripheral(ENCODER_SPI_GPIO, &GPIO_InitStructure);

    /* CS (PB0) 推挽输出, 空闲高 */
    GPIO_InitStructure.GPIO_Mode  = GPIO_Mode_Out_PP;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_InitStructure.Pin        = ENCODER_PIN_CS;
    GPIO_InitPeripheral(ENCODER_CS_GPIO, &GPIO_InitStructure);
    Encoder_CS_High();

    /* SPI1: 主机, Mode 1 (CPOL=0, CPHA=1), 16位, MSB优先
     * AS5047P datasheet: SPI mode=1 (CPOL=0, CPHA=1)
     * 最高时钟频率: 10 MHz */
    SPI_InitStruct(&SPI_InitStructure);
    SPI_InitStructure.DataDirection = SPI_DIR_DOUBLELINE_FULLDUPLEX;
    SPI_InitStructure.SpiMode       = SPI_MODE_MASTER;
    SPI_InitStructure.DataLen       = SPI_DATA_SIZE_16BITS;
    SPI_InitStructure.CLKPOL        = SPI_CLKPOL_LOW;     /* CPOL=0 */
    SPI_InitStructure.CLKPHA        = SPI_CLKPHA_SECOND_EDGE; /* CPHA=1 */
    SPI_InitStructure.NSS           = SPI_NSS_SOFT;
    SPI_InitStructure.BaudRatePres  = SPI_BR_PRESCALER_16; /* PCLK2/16, 约4.5MHz@72MHz, 安全 */
    SPI_InitStructure.FirstBit      = SPI_FB_MSB;
    SPI_InitStructure.CRCPoly       = 7;
    SPI_Init(ENCODER_SPI, &SPI_InitStructure);
    SPI_SetNssLevel(ENCODER_SPI, SPI_NSS_HIGH);
    SPI_Enable(ENCODER_SPI, ENABLE);

    /* 刷新管道: 多读几次使数据稳定 */
    Encoder_ReadAngle();
    Encoder_ReadAngle();
    last_angle    = Encoder_ReadAngle();
    current_angle = last_angle;
    total_angle   = 0;
    revolutions   = 0;
    error_flag    = 0;
}

/* ========== 读取角度原始值 ==========
 * AS5047P两帧读取机制 (datasheet "SPI Transaction"):
 *   帧1: 主机发送读命令 (带偶校验), 从机返回无效数据
 *   帧2: 主机发送NOP(0x0000), 同时从机返回角度数据
 *
 * 数据帧格式:
 *   Bit 15: 偶校验位 (even parity of bits 14:0)
 *   Bit 14: EF (Error Flag) - 1=通信错误
 *   Bit 13:0: 角度数据 (14位)
 *
 * 返回: 14位角度值 (0-16383), 出错时返回0并设置error_flag
 */
uint16_t Encoder_ReadAngle(void)
{
    uint16_t angle_raw;
    uint16_t read_cmd;
    uint8_t  parity_ok;

    /* 构造读命令: R/W=1(bit14), 地址=ANGLECOM(0x3FFF)
     * 加上偶校验位(bit15) */
    read_cmd = 0x4000 | AS5047P_REG_ANGLECOM;
    read_cmd |= (uint16_t)AS5047_Parity(read_cmd) << 15;

    /* ---- 帧1: 发送读命令 ---- */
    Encoder_CS_Low();
    SPI_Transfer16(read_cmd);
    Encoder_CS_High();

    /* 帧间延迟: tCSn_CSn >= 350ns, 这里加几个循环足够 */
    for (volatile uint32_t i = 0; i < 10; i++)
        ;

    /* ---- 帧2: 发送NOP, 接收角度数据 ---- */
    Encoder_CS_Low();
    angle_raw = SPI_Transfer16(0x0000);  /* NOP */
    Encoder_CS_High();

    /* 验证偶校验 */
    parity_ok = AS5047_VerifyParity(angle_raw);
    if (!parity_ok)
    {
        error_flag = 1;
        return 0;  /* 校验失败, 返回0 */
    }

    /* 检查EF位 (Error Flag, bit 14) */
    if (angle_raw & 0x4000)
    {
        error_flag = 1;
        return 0;
    }

    error_flag = 0;
    return angle_raw & 0x3FFF;  /* 低14位角度数据 */
}

/* ========== 获取转速(RPM) ==========
 * 同时更新累计角度和圈数
 * 必须以ENCODER_SAMPLE_PERIOD_S的固定周期调用
 */
int16_t Encoder_GetRPM(void)
{
    int32_t diff;
    float rpm;

    current_angle = Encoder_ReadAngle();

    if (error_flag)
    {
        /* 编码器读取失败, 返回0速度 */
        return 0;
    }

    /* 计算角度差, 处理回绕 (14位=16384) */
    diff = (int32_t)current_angle - (int32_t)last_angle;
    if (diff > (ENCODER_RESOLUTION / 2))
        diff -= ENCODER_RESOLUTION;
    else if (diff < -(ENCODER_RESOLUTION / 2))
        diff += ENCODER_RESOLUTION;

    /* 更新累计角度和圈数 */
    total_angle += diff;
    revolutions = (int16_t)(total_angle / ENCODER_RESOLUTION);

    last_angle = current_angle;

    /* RPM = (diff / resolution) * (60 / sample_period) */
    rpm = (float)diff * 60.0f / ((float)ENCODER_RESOLUTION * ENCODER_SAMPLE_PERIOD_S);

    return (int16_t)rpm;
}

/* ========== 复位编码器 ========== */
void Encoder_Reset(void)
{
    last_angle    = Encoder_ReadAngle();
    current_angle = last_angle;
    total_angle   = 0;
    revolutions   = 0;
    error_flag    = 0;
}

/* ========== 查询接口 ========== */
uint16_t Encoder_GetCurrentAngle(void)
{
    return current_angle;
}

int32_t Encoder_GetTotalAngle(void)
{
    return total_angle;
}

int16_t Encoder_GetRevolutions(void)
{
    return revolutions;
}

uint8_t Encoder_GetErrorFlag(void)
{
    return error_flag;
}
