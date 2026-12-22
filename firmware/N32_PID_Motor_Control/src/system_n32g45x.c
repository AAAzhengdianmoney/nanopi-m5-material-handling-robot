#include "n32g45x.h"

#define VECT_TAB_OFFSET 0x0

uint32_t SystemCoreClock = 8000000;

const uint8_t AHBPrescTable[16] = {0, 0, 0, 0, 0, 0, 0, 0, 1, 2, 3, 4, 6, 7, 8, 9};

void SystemInit(void)
{
#if (__FPU_PRESENT == 1) && (__FPU_USED == 1)
    SCB->CPACR |= ((3UL << 10 * 2) | (3UL << 11 * 2));
#endif
    SCB->VTOR = FLASH_BASE | VECT_TAB_OFFSET;
}

void SystemCoreClockUpdate(void)
{
    uint32_t tmp, pllmull, pllsource;

    tmp = RCC->CFG & RCC_CFG_SCLKSTS;

    switch (tmp)
    {
    case 0x00:
        SystemCoreClock = HSI_VALUE;
        break;
    case 0x04:
        SystemCoreClock = HSE_VALUE;
        break;
    case 0x08:
        pllmull   = RCC->CFG & RCC_CFG_PLLMULFCT;
        pllsource = RCC->CFG & RCC_CFG_PLLSRC;

        if ((pllmull & RCC_CFG_PLLMULFCT_4) == 0)
            pllmull = (pllmull >> 18) + 2;
        else
            pllmull = ((pllmull >> 18) - 496) + 1;

        if (pllsource == 0x00)
            SystemCoreClock = (HSI_VALUE >> 1) * pllmull;
        else if ((RCC->CFG & RCC_CFG_PLLHSEPRES) != (uint32_t)RESET)
            SystemCoreClock = (HSE_VALUE >> 1) * pllmull;
        else
            SystemCoreClock = HSE_VALUE * pllmull;
        break;
    default:
        SystemCoreClock = HSI_VALUE;
        break;
    }

    tmp = AHBPrescTable[((RCC->CFG & RCC_CFG_AHBPRES) >> 4)];
    SystemCoreClock >>= tmp;
}
