/* ============================================================
 * 最简诊断程序 - 判断程序是否跑起来
 * 只做一件事: PA3 引脚 1秒翻转一次
 *
 * 测试方法:
 * 1. 把此文件内容替换 main.c
 * 2. 编译烧录
 * 3. 用万用表测 PA3 (DIR引脚) 电压
 *    -> 0V 和 3.3V 之间来回跳 = 程序跑起来了 ✅
 *    -> 一直0V 或 一直3.3V = 程序没跑起来 ❌
 * ============================================================ */

#include "n32g45x.h"

/* 软件延时 (大约1秒 @ 8MHz HSI) */
static void delay_about_1sec(void)
{
    volatile uint32_t i;
    for (i = 0; i < 800000; i++)
    {
        __NOP();
    }
}

int main(void)
{
    /* ---- 1. 使能GPIOA时钟 ---- */
    RCC->APB2PCLKEN |= RCC_APB2_PERIPH_GPIOA;

    /* ---- 2. 配置 PA3 为推挽输出 ----
     * PA3 在 PL_CFG 的 bit12~bit15
     * MODE = 11 (50MHz输出)
     * CNF  = 00 (通用推挽)
     * 所以 4bit = 0011 = 0x3 */
    GPIOA->PL_CFG &= ~(0x0F << 12);  /* 清除PA3原有配置 */
    GPIOA->PL_CFG |=  (0x03 << 12);  /* 推挽输出, 50MHz */

    /* ---- 3. 主循环: 翻转PA3 ---- */
    while (1)
    {
        /* PA3 置高 */
        GPIOA->PBSC = (1 << 3);
        delay_about_1sec();

        /* PA3 置低 */
        GPIOA->PBC = (1 << 3);
        delay_about_1sec();
    }
}
