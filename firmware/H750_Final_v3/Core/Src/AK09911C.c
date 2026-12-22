#include "AK09911C.h"

/* ==================== 私有函数声明 ==================== */
static uint8_t AK09911C_ReadReg(AK09911C_Dev_t *dev, uint8_t reg);
static void    AK09911C_WriteReg(AK09911C_Dev_t *dev, uint8_t reg, uint8_t val);
static uint8_t AK09911C_ReadRegs(AK09911C_Dev_t *dev, uint8_t reg, uint8_t *buf, uint8_t len);
static void    AK09911C_ApplyFilter(AK09911C_Dev_t *dev, float x, float y, float z);

/* ==================== 低层 I2C 通信 ==================== */

static uint8_t AK09911C_ReadReg(AK09911C_Dev_t *dev, uint8_t reg)
{
    uint8_t val = 0xFF;
    HAL_StatusTypeDef status;

    status = HAL_I2C_Master_Transmit(dev->hi2c, AK09911C_I2C_ADDR, &reg, 1, 100);
    if (status != HAL_OK) {
        __HAL_I2C_CLEAR_FLAG(dev->hi2c, I2C_FLAG_AF);
        return 0xFF;
    }
    status = HAL_I2C_Master_Receive(dev->hi2c, AK09911C_I2C_ADDR, &val, 1, 100);
    if (status != HAL_OK) {
        __HAL_I2C_CLEAR_FLAG(dev->hi2c, I2C_FLAG_AF);
        return 0xFF;
    }
    return val;
}

static void AK09911C_WriteReg(AK09911C_Dev_t *dev, uint8_t reg, uint8_t val)
{
    uint8_t buf[2] = {reg, val};
    HAL_StatusTypeDef status;

    status = HAL_I2C_Master_Transmit(dev->hi2c, AK09911C_I2C_ADDR, buf, 2, 100);
    if (status != HAL_OK) {
        __HAL_I2C_CLEAR_FLAG(dev->hi2c, I2C_FLAG_AF);
    }
}

static uint8_t AK09911C_ReadRegs(AK09911C_Dev_t *dev, uint8_t reg, uint8_t *buf, uint8_t len)
{
    HAL_StatusTypeDef status;

    status = HAL_I2C_Master_Transmit(dev->hi2c, AK09911C_I2C_ADDR, &reg, 1, 100);
    if (status != HAL_OK) {
        __HAL_I2C_CLEAR_FLAG(dev->hi2c, I2C_FLAG_AF);
        return 1;
    }
    status = HAL_I2C_Master_Receive(dev->hi2c, AK09911C_I2C_ADDR, buf, len, 100);
    if (status != HAL_OK) {
        __HAL_I2C_CLEAR_FLAG(dev->hi2c, I2C_FLAG_AF);
        return 1;
    }
    return 0;
}

/* ==================== 滑动平均滤波 ==================== */

static void AK09911C_ApplyFilter(AK09911C_Dev_t *dev, float x, float y, float z)
{
    if (dev->filterCount < dev->filterCoeff) {
        dev->filteredX += x;
        dev->filteredY += y;
        dev->filteredZ += z;
        dev->filterCount++;
    } else {
        /* 均值滤波 + 指数滑动 */
        dev->filteredX = dev->filteredX / dev->filterCount;
        dev->filteredY = dev->filteredY / dev->filterCount;
        dev->filteredZ = dev->filteredZ / dev->filterCount;

        dev->filteredX = ((dev->filteredX * (dev->filterCoeff - 1)) + x) / dev->filterCoeff;
        dev->filteredY = ((dev->filteredY * (dev->filterCoeff - 1)) + y) / dev->filterCoeff;
        dev->filteredZ = ((dev->filteredZ * (dev->filterCoeff - 1)) + z) / dev->filterCoeff;
    }
}

/* ==================== 公共 API ==================== */

uint8_t AK09911C_Init(AK09911C_Dev_t *dev, I2C_HandleTypeDef *hi2c)
{
    dev->hi2c = hi2c;
    dev->magResolution = 0.15f;
    dev->filterEnabled = 0;
    dev->filterCoeff = 10;
    dev->filteredX = dev->filteredY = dev->filteredZ = 0.0f;
    dev->lastX = dev->lastY = dev->lastZ = 0.0f;
    dev->filterCount = 0;
    dev->initialized = 0;

    if (AK09911C_IsConnected(dev) != 0) {
        return 1;
    }

    /* 复位传感器 */
    AK09911C_WriteReg(dev, AK09911C_REG_CNTL3, 0x01);
    HAL_Delay(100);

    /* 验证DeviceID (WIA2 = 0x05 for AK09911C) */
    if (AK09911C_GetDeviceID(dev) != 0x05) {
        return 2;
    }

    /* 初始化为掉电模式 */
    AK09911C_SetMode(dev, AK09911C_MODE_POWERDOWN);

    dev->initialized = 1;
    return 0;
}

uint8_t AK09911C_IsConnected(AK09911C_Dev_t *dev)
{
    return (HAL_I2C_IsDeviceReady(dev->hi2c, AK09911C_I2C_ADDR, 3, 100) == HAL_OK) ? 0 : 1;
}

uint8_t AK09911C_GetDeviceID(AK09911C_Dev_t *dev)
{
    return AK09911C_ReadReg(dev, AK09911C_REG_WIA2);
}

uint8_t AK09911C_ReadRegByte(AK09911C_Dev_t *dev, uint8_t reg)
{
    return AK09911C_ReadReg(dev, reg);
}

void AK09911C_SetMode(AK09911C_Dev_t *dev, uint8_t mode)
{
    AK09911C_WriteReg(dev, AK09911C_REG_CNTL2, mode);
}

void AK09911C_EnableFilter(AK09911C_Dev_t *dev, uint8_t enable)
{
    dev->filterEnabled = enable;
    if (!enable) {
        dev->filteredX = dev->filteredY = dev->filteredZ = 0.0f;
        dev->filterCount = 0;
    }
}

void AK09911C_SetFilterCoeff(AK09911C_Dev_t *dev, uint8_t coeff)
{
    dev->filterCoeff = (coeff > 0) ? coeff : 1;
}

uint8_t AK09911C_ReadRawData(AK09911C_Dev_t *dev, int16_t *x, int16_t *y, int16_t *z)
{
    uint8_t rawData[6];

    /* 检查数据就绪位 */
    uint8_t st1 = AK09911C_ReadReg(dev, AK09911C_REG_ST1);
    if (!(st1 & 0x01)) {
        return 1;  /* 数据未就绪 */
    }

    /* 连续读取6字节磁场数据 */
    if (AK09911C_ReadRegs(dev, AK09911C_REG_HXL, rawData, 6) != 0) {
        return 2;  /* 读取失败 */
    }

    /* 拼接16位数据 (小端序) */
    *x = ((int16_t)rawData[1] << 8) | rawData[0];
    *y = ((int16_t)rawData[3] << 8) | rawData[2];
    *z = ((int16_t)rawData[5] << 8) | rawData[4];

    /* 检查溢出位 */
    uint8_t st2 = AK09911C_ReadReg(dev, AK09911C_REG_ST2);
    if (st2 & 0x08) {
        return 3;  /* 数据溢出 */
    }

    return 0;
}

uint8_t AK09911C_ReadMagDataMicroT(AK09911C_Dev_t *dev, float *x, float *y, float *z)
{
    int16_t rawX, rawY, rawZ;
    uint8_t ret = AK09911C_ReadRawData(dev, &rawX, &rawY, &rawZ);
    if (ret != 0) {
        return ret;
    }

    *x = rawX * dev->magResolution;
    *y = rawY * dev->magResolution;
    *z = rawZ * dev->magResolution;

    if (dev->filterEnabled) {
        AK09911C_ApplyFilter(dev, *x, *y, *z);
        *x = dev->filteredX;
        *y = dev->filteredY;
        *z = dev->filteredZ;
    }

    return 0;
}

uint8_t AK09911C_ReadFilteredMagData(AK09911C_Dev_t *dev, float *x, float *y, float *z)
{
    int16_t rawX, rawY, rawZ;
    uint8_t ret = AK09911C_ReadRawData(dev, &rawX, &rawY, &rawZ);
    if (ret != 0) {
        return ret;
    }

    float fX = rawX * dev->magResolution;
    float fY = rawY * dev->magResolution;
    float fZ = rawZ * dev->magResolution;

    AK09911C_ApplyFilter(dev, fX, fY, fZ);
    *x = dev->filteredX;
    *y = dev->filteredY;
    *z = dev->filteredZ;

    return 0;
}

uint8_t AK09911C_ReadEnhancedMagData(AK09911C_Dev_t *dev, float *x, float *y, float *z)
{
    int16_t rawX, rawY, rawZ;
    uint8_t ret = AK09911C_ReadRawData(dev, &rawX, &rawY, &rawZ);
    if (ret != 0) {
        return ret;
    }

    float fX = rawX * dev->magResolution;
    float fY = rawY * dev->magResolution;
    float fZ = rawZ * dev->magResolution;

    /* 一阶低通滤波: alpha=0.1, 时间常数~0.1s@100Hz */
    /* 首次测量直接赋值, 避免从0缓慢爬升 */
    if (dev->lastX == 0.0f && dev->lastY == 0.0f && dev->lastZ == 0.0f) {
        dev->lastX = fX;
        dev->lastY = fY;
        dev->lastZ = fZ;
    } else {
        const float alpha = 0.1f;
        dev->lastX = alpha * fX + (1.0f - alpha) * dev->lastX;
        dev->lastY = alpha * fY + (1.0f - alpha) * dev->lastY;
        dev->lastZ = alpha * fZ + (1.0f - alpha) * dev->lastZ;
    }

    *x = dev->lastX;
    *y = dev->lastY;
    *z = dev->lastZ;

    return 0;
}

uint8_t AK09911C_ReadBurstData(AK09911C_Dev_t *dev, float *x, float *y, float *z, float *temp)
{
    uint8_t rawData[8];

    uint8_t st1 = AK09911C_ReadReg(dev, AK09911C_REG_ST1);
    if (!(st1 & 0x01)) {
        return 1;
    }

    /* 连续读取8字节: 磁力6字节 + 温度1字节 + ST2 */
    if (AK09911C_ReadRegs(dev, AK09911C_REG_HXL, rawData, 8) != 0) {
        return 2;
    }

    int16_t rawX = ((int16_t)rawData[1] << 8) | rawData[0];
    int16_t rawY = ((int16_t)rawData[3] << 8) | rawData[2];
    int16_t rawZ = ((int16_t)rawData[5] << 8) | rawData[4];

    /* 温度: 25°C + rawTemp/0.5°C */
    int8_t rawTemp = (int8_t)rawData[6];
    *temp = 25.0f + ((float)rawTemp / 0.5f);

    if (rawData[7] & 0x08) {
        return 3;
    }

    *x = rawX * dev->magResolution;
    *y = rawY * dev->magResolution;
    *z = rawZ * dev->magResolution;

    return 0;
}

float AK09911C_CalcHeading(float x, float y)
{
    float heading = atan2f(y, x) * 57.29578f;  /* 180/PI */
    if (heading < 0) {
        heading += 360.0f;
    }
    return heading;
}

float AK09911C_CalcMagnitude(float x, float y, float z)
{
    return sqrtf(x * x + y * y + z * z);
}

uint8_t AK09911C_SelfTest(AK09911C_Dev_t *dev)
{
    int16_t x, y, z;

    AK09911C_SetMode(dev, AK09911C_MODE_POWERDOWN);
    AK09911C_SetMode(dev, AK09911C_MODE_SELFTEST);
    HAL_Delay(100);

    if (AK09911C_ReadRawData(dev, &x, &y, &z) != 0) {
        AK09911C_SetMode(dev, AK09911C_MODE_POWERDOWN);
        return 2;
    }

    AK09911C_SetMode(dev, AK09911C_MODE_POWERDOWN);

    float fx = x * dev->magResolution;
    float fy = y * dev->magResolution;
    float fz = z * dev->magResolution;

    if ((fx > -50 && fx < -100) && (fy > -50 && fy < -100) && (fz > -200 && fz < -250)) {
        return 0;
    } else {
        return 1;
    }
}