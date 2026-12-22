/* ============================================================
 *  寄存器级最简测试 - 直接操作寄存器, 不用库函数, 不用中断
 * ============================================================
 * 目的: 排除所有软件复杂性, 验证硬件是否正常
 *
 * 功能:
 *   1. 系统时钟 = HSE * 18 = 144MHz
 *   2. USART1 115200 打印状态
 *   3. PA3 = DIR (推挽输出), PA4 = STEP (推挽输出)
 *   4. 主循环里软件翻转PA4产生STEP脉冲 (~2kHz = 75RPM)
 *   5. 每1秒打印一次状态
 *
 * 使用方法:
 *   用此文件替换 main.c 编译烧录
 *   如果电机不转, 100%是硬件问题 (ENN/VM/电机线序)
 * ============================================================ */

#include "n32g45x.h"
#include <stdio.h>
#include <stdarg.h>

/* ========== 简易延时 ========== */
static void delay_us(uint32_t us)
{
    /* 144MHz: 1us ≈ 18个循环 (粗略) */
    volatile uint32_t i;
    while (us--)
        for (i = 0; i < 18; i++)
            ;
}

static void delay_ms(uint32_t ms)
{
    while (ms--)
        delay_us(1000);
}

/* ========== USART1 发送 ========== */
static void uart_putc(char c)
{
    while ((USART1->STS & USART_FLAG_TXDE) == 0)
        ;
    USART1->DAT = (uint16_t)c;
}

static void uart_puts(const char *s)
{
    while (*s)
    {
        if (*s == '\n')
            uart_putc('\r');
        uart_putc(*s++);
    }
}

static int uart_printf(const char *fmt, ...)
{
    char buf[128];
    va_list ap;
    int n;
    va_start(ap, fmt);
    n = vsprintf(buf, fmt, ap);
    va_end(ap);
    uart_puts(buf);
    return n;
}

/* ========== 时钟初始化 ========== */
static void clock_init(void)
{
    /* 使能HSE */
    RCC->CTRL |= RCC_CTRL_HSEEN;
    while ((RCC->CTRL & RCC_CTRL_HSERDF) == 0)
        ;

    /* 配置PLL: HSE(8MHz) * 18 = 144MHz */
    RCC->CTRL &= ~RCC_CTRL_PLLEN;  /* 先关PLL */
    while (RCC->CTRL & RCC_CTRL_PLLRDF)
        ;

    RCC->CFG &= ~(RCC_CFG_PLLSRC | RCC_CFG_PLLMULT);
    RCC->CFG |= RCC_CFG_PLLSRC_HSE;       /* PLL源 = HSE */
    RCC->CFG |= RCC_CFG_PLLMULT_18;        /* x18 */

    /* AHB = SYSCLK/1, APB1 = HCLK/4, APB2 = HCLK/2 */
    RCC->CFG &= ~(RCC_CFG_HCLK | RCC_CFG_PCLK1 | RCC_CFG_PCLK2);
    RCC->CFG |= RCC_CFG_PCLK1_DIV4;
    RCC->CFG |= RCC_CFG_PCLK2_DIV2;

    /* 设置FLASH延迟 (144MHz需要5个wait state) */
    FLASH->AC = (FLASH->AC & ~FLASH_AC_LATENCY) | FLASH_AC_LATENCY_5;

    /* 使能PLL */
    RCC->CTRL |= RCC_CTRL_PLLEN;
    while ((RCC->CTRL & RCC_CTRL_PLLRDF) == 0)
        ;

    /* 切换系统时钟到PLL */
    RCC->CFG &= ~RCC_CFG_SCLKSW;
    RCC->CFG |= RCC_CFG_SCLKSW_PLL;
    while ((RCC->CFG & RCC_CFG_SCLKSTS) != RCC_CFG_SCLKSTS_PLL)
        ;

    SystemCoreClock = 144000000;
}

/* ========== USART1初始化 ========== */
static void uart_init(void)
{
    /* 使能GPIOA和USART1时钟 (APB2) */
    RCC->APB2PCLKEN |= RCC_APB2_PERIPH_GPIOA | RCC_APB2_PERIPH_USART1;

    /* PA9 (TX) 复用推挽 50MHz
     * PH_CFG: bit4-7 控制PA9
     * 1011 = AF_PP 50MHz */
    GPIOA->PH_CFG &= ~(0x0F << 4);
    GPIOA->PH_CFG |= (0x0B << 4);

    /* USART1: 115200, 8N1
     * APB2时钟 = 72MHz (HCLK/2 = 144/2=72)
     * BRR = fCK / baudrate = 72000000 / 115200 = 625 */
    USART1->BRCF = 72000000 / 115200;
    USART1->CTRL1 = USART_CTRL1_UE | USART_CTRL1_TE;  /* 使能 + 发送 */
}

/* ========== GPIO初始化 (PA3=DIR, PA4=STEP) ========== */
static void gpio_init(void)
{
    /* PA3: 推挽输出 50MHz
     * PL_CFG: bit12-15 控制PA3
     * 0011 = GP_PP 50MHz */
    GPIOA->PL_CFG &= ~(0x0F << 12);
    GPIOA->PL_CFG |= (0x03 << 12);

    /* PA4: 推挽输出 50MHz
     * PL_CFG: bit16-19 控制PA4
     * 0011 = GP_PP 50MHz */
    GPIOA->PL_CFG &= ~(0x0F << 16);
    GPIOA->PL_CFG |= (0x03 << 16);

    /* DIR = HIGH (正转) */
    GPIOA->PBSC = GPIO_PIN_3;

    /* STEP = LOW */
    GPIOA->PBC = GPIO_PIN_4;
}

/* ========== 读取PB8 (DIAG) 引脚电平 ========== */
static uint8_t read_diag_pin(void)
{
    /* 使能GPIOB时钟 */
    RCC->APB2PCLKEN |= RCC_APB2_PERIPH_GPIOB;

    /* PB8: 上拉输入
     * PH_CFG: bit0-3 控制PB8
     * 1000 = 上拉/下拉输入
     * 然后通过PBSC设置上拉 */
    GPIOB->PH_CFG &= ~(0x0F << 0);
    GPIOB->PH_CFG |= (0x08 << 0);  /* 上拉/下拉输入 */
    GPIOB->PBSC = GPIO_PIN_8;       /* 上拉 */

    return (GPIOB->PID & GPIO_PIN_8) ? 1 : 0;
}

/* ========== 主函数 ========== */
int main(void)
{
    uint32_t step_count = 0;
    uint32_t print_counter = 0;
    uint8_t diag_val;

    clock_init();
    uart_init();
    gpio_init();

    uart_puts("\n\n========================================\n");
    uart_puts("  REGISTER-LEVEL MOTOR TEST\n");
    uart_puts("========================================\n");
    uart_puts("  SystemClock: 144MHz (HSE*18)\n");
    uart_puts("  USART1: 115200 baud\n");
    uart_puts("  PA3 = DIR (HIGH = CW)\n");
    uart_puts("  PA4 = STEP (software toggle)\n");
    uart_puts("  Step freq: ~2000 Hz (~75 RPM)\n");
    uart_puts("----------------------------------------\n");

    /* 读DIAG引脚 */
    diag_val = read_diag_pin();
    uart_printf("  DIAG (PB8): %s (1=HIGH=OK, 0=LOW=FAULT)\n",
                diag_val ? "HIGH-OK" : "LOW-FAULT!");

    if (!diag_val)
    {
        uart_puts("  >>> TMC2209 DIAG = LOW (FAULT) <<<\n");
        uart_puts("  Possible causes:\n");
        uart_puts("    1. ENN pin not grounded (driver disabled)\n");
        uart_puts("    2. VM motor power not connected\n");
        uart_puts("    3. Motor short circuit or open load\n");
        uart_puts("    4. Driver over temperature\n");
    }

    uart_puts("----------------------------------------\n");
    uart_puts("  Starting STEP output in 1 sec...\n");
    uart_puts("========================================\n\n");

    delay_ms(1000);

    while (1)
    {
        /* STEP HIGH (上升沿 = 1个微步) */
        GPIOA->PBSC = GPIO_PIN_4;
        delay_us(250);  /* 250us高电平 */

        /* STEP LOW */
        GPIOA->PBC = GPIO_PIN_4;
        delay_us(250);  /* 250us低电平 */

        step_count++;

        /* 每2000个脉冲(=1圈@1600steps)打印一次 */
        if (++print_counter >= 2000)
        {
            print_counter = 0;
            uart_printf("STEP running: %lu pulses (~%lu rev)\n",
                        step_count, step_count / 1600);
        }
    }
}
