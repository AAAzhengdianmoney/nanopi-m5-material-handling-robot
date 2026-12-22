#include "clock_config.h"

#define CLOCK_TIMEOUT 0x8000

static void SetFlashLatency(uint32_t sysclk_freq)
{
    uint32_t tmp = FLASH->AC;
    tmp &= (uint32_t)~FLASH_AC_LATENCY;
    tmp |= (uint32_t)((sysclk_freq - 1) / 32000000);
    FLASH->AC = tmp;
}

static uint32_t WaitFlag(uint8_t flag, uint32_t timeout)
{
    while (RCC_GetFlagStatus(flag) == RESET)
    {
        if (timeout == 0)
            return 0;
        timeout--;
    }
    return 1;
}

static uint32_t WaitSysclkSrc(uint8_t src, uint32_t timeout)
{
    while ((RCC->CFG & RCC_CFG_SCLKSTS) != (uint32_t)src)
    {
        if (timeout == 0)
            return 0;
        timeout--;
    }
    return 1;
}

void Clock_Init(void)
{
    RCC_ClocksType clocks;

    RCC_GetClocksFreqValue(&clocks);

    if ((RCC->CFG & RCC_CFG_SCLKSTS) == 0x08)
    {
        SystemCoreClock = clocks.SysclkFreq;
        return;
    }

    RCC_EnableHsi(ENABLE);
    WaitFlag(RCC_FLAG_HSIRD, CLOCK_TIMEOUT);

    RCC->CFG &= (uint32_t)~RCC_CFG_SCLKSW;
    RCC->CFG |= RCC_CFG_SCLKSW_HSI;
    WaitSysclkSrc(0x00, CLOCK_TIMEOUT);

    RCC_EnablePll(DISABLE);

    RCC_ConfigHse(RCC_HSE_ENABLE);
    if (WaitFlag(RCC_FLAG_HSERD, CLOCK_TIMEOUT))
    {
        RCC_ConfigPll(RCC_PLL_SRC_HSE_DIV1, RCC_PLL_MUL_18);
        RCC_EnablePll(ENABLE);

        if (WaitFlag(RCC_FLAG_PLLRD, CLOCK_TIMEOUT))
        {
            SetFlashLatency(144000000);
            RCC_ConfigHclk(RCC_SYSCLK_DIV1);
            RCC_ConfigPclk1(RCC_HCLK_DIV4);
            RCC_ConfigPclk2(RCC_HCLK_DIV2);

            RCC_ConfigSysclk(RCC_SYSCLK_SRC_PLLCLK);
            if (WaitSysclkSrc(0x08, CLOCK_TIMEOUT))
            {
                SystemCoreClock = 144000000;
                return;
            }
        }
    }

    RCC_EnablePll(DISABLE);
    RCC_ConfigPll(RCC_PLL_SRC_HSI_DIV2, RCC_PLL_MUL_32);
    RCC_EnablePll(ENABLE);

    if (WaitFlag(RCC_FLAG_PLLRD, CLOCK_TIMEOUT))
    {
        SetFlashLatency(128000000);
        RCC_ConfigHclk(RCC_SYSCLK_DIV1);
        RCC_ConfigPclk1(RCC_HCLK_DIV4);
        RCC_ConfigPclk2(RCC_HCLK_DIV2);

        RCC_ConfigSysclk(RCC_SYSCLK_SRC_PLLCLK);
        if (WaitSysclkSrc(0x08, CLOCK_TIMEOUT))
        {
            SystemCoreClock = 128000000;
            return;
        }
    }

    SetFlashLatency(8000000);
    RCC_ConfigHclk(RCC_SYSCLK_DIV1);
    RCC_ConfigPclk1(RCC_HCLK_DIV1);
    RCC_ConfigPclk2(RCC_HCLK_DIV1);
    SystemCoreClock = 8000000;
}

uint32_t Clock_GetAPB1Freq(void)
{
    RCC_ClocksType clocks;
    RCC_GetClocksFreqValue(&clocks);
    return clocks.Pclk1Freq;
}

uint32_t Clock_GetAPB1TimerFreq(void)
{
    RCC_ClocksType clocks;
    RCC_GetClocksFreqValue(&clocks);
    if (clocks.Pclk1Freq != clocks.HclkFreq)
        return clocks.Pclk1Freq * 2;
    return clocks.Pclk1Freq;
}

uint32_t Clock_GetAPB2TimerFreq(void)
{
    RCC_ClocksType clocks;
    RCC_GetClocksFreqValue(&clocks);
    if (clocks.Pclk2Freq != clocks.HclkFreq)
        return clocks.Pclk2Freq * 2;
    return clocks.Pclk2Freq;
}
