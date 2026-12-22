#ifndef __MOTOR_H__
#define __MOTOR_H__

#include "n32g45x.h"

/*
 * TMC2209-LA Stepper Motor Driver Interface
 * ==========================================
 *
 * Hardware connections (from netlist):
 *   TMC2209-LA STEP   -> PA4 (rising edge = one microstep)
 *   TMC2209-LA DIR    -> PA3 (high = CW, low = CCW)
 *   TMC2209-LA ENN    -> R18(20k)->VCC (原上拉禁用, 现已硬件改接GND使能)
 *   TMC2209-LA MS1/MS2-> GND (internal pull-down = 8 microsteps)
 *   TMC2209-LA SPREAD -> PB1 (LOW=StealthChop, HIGH=SpreadCycle)
 *   TMC2209-LA DIAG   -> PB8 (开漏输出, 低电平有效=错误)
 *                         用MCU内部上拉, 正常=高, 错误=低
 *   TMC2209-LA PDN_UART -> not connected (no UART configuration)
 *   TMC2209-LA VREF   -> R7(10k)/R8(12k)分压 = 5V*10/22 ≈ 2.27V
 *                         I_RMS ≈ VREF * 0.71 ≈ 1.61A (0.11Ω sense)
 *
 * Microstep resolution (MS1/MS2 pins):
 *   MS2  MS1  Resolution  Steps/rev(1.8deg)
 *   GND  GND  8           1600  <-- default
 *   GND  VCC  16          3200
 *   VCC  GND  32          6400
 *   VCC  VCC  64          12800
 *
 * STEP timing: min 350ns high / 350ns low, active edge = rising
 *
 * Step pulse generation:
 *   TIM4 update interrupt toggles PA4 (50% duty cycle square wave).
 *   Timer overflow rate = 2 * step_freq, rising edges = step_freq.
 *   At 20kHz max, pulse high/low = 25us (well above 350ns minimum).
 */

/* GPIO pins */
#define MOTOR_STEP_GPIO        GPIOA
#define MOTOR_STEP_GPIO_CLK    RCC_APB2_PERIPH_GPIOA
#define MOTOR_STEP_PIN         GPIO_PIN_4

#define MOTOR_DIR_GPIO         GPIOA
#define MOTOR_DIR_GPIO_CLK     RCC_APB2_PERIPH_GPIOA
#define MOTOR_DIR_PIN          GPIO_PIN_3

#define MOTOR_SPREAD_GPIO      GPIOB
#define MOTOR_SPREAD_GPIO_CLK  RCC_APB2_PERIPH_GPIOB
#define MOTOR_SPREAD_PIN       GPIO_PIN_1

#define MOTOR_DIAG_GPIO        GPIOB
#define MOTOR_DIAG_GPIO_CLK    RCC_APB2_PERIPH_GPIOB
#define MOTOR_DIAG_PIN         GPIO_PIN_8

/* TIM4 for step pulse generation */
#define MOTOR_STEP_TIM         TIM4
#define MOTOR_STEP_TIM_CLK     RCC_APB1_PERIPH_TIM4

/* Stepper motor: 200 steps/rev * 8 microsteps = 1600 */
#define MOTOR_STEPS_PER_REV    1600

/* Step frequency range (Hz) */
#define MOTOR_MAX_STEP_FREQ    20000
#define MOTOR_MIN_STEP_FREQ    15

/* Maximum RPM: (20000 * 60) / 1600 = 750 */
#define MOTOR_MAX_RPM          (MOTOR_MAX_STEP_FREQ * 60 / MOTOR_STEPS_PER_REV)

/* Chopper mode */
typedef enum
{
    MOTOR_CHOP_STEALTHCHOP = 0,  /* SPREAD=LOW, 静音 */
    MOTOR_CHOP_SPREADCYCLE = 1   /* SPREAD=HIGH, 高动态 */
} MotorChopMode_TypeDef;

typedef enum
{
    MOTOR_DIR_CW  = 0,
    MOTOR_DIR_CCW = 1
} MotorDir_TypeDef;

void Motor_Init(void);
void Motor_SetStepFreq(uint32_t freq);
void Motor_SetDirection(MotorDir_TypeDef dir);
void Motor_SetSpeed(int16_t speed_rpm);
void Motor_Stop(void);
void Motor_SetChopMode(MotorChopMode_TypeDef mode);
uint8_t Motor_ReadDiag(void);
uint8_t Motor_IsRunning(void);
int16_t Motor_GetSetSpeed(void);

#endif /* __MOTOR_H__ */
