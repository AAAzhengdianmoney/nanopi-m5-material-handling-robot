/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "FreeRTOS.h"
#include "cmsis_os2.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <stdio.h>
#include <stdarg.h>
#include <string.h>
#include <math.h>
#include "motion_tracker.h"
#include "chassis_control.h"
#include "pose_controller.h"
#include "m5_protocol.h"
#include "dma_uart.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

I2C_HandleTypeDef hi2c1;

SPI_HandleTypeDef hspi1;
SPI_HandleTypeDef hspi4;

TIM_HandleTypeDef htim2;

UART_HandleTypeDef huart1;
UART_HandleTypeDef huart2;
UART_HandleTypeDef huart3;

FDCAN_HandleTypeDef hfdcan2;

/* Definitions for defaultTask */
osThreadId_t defaultTaskHandle;
const osThreadAttr_t defaultTask_attributes = {
  .name = "defaultTask",
  .stack_size = 2048,
  .priority = (osPriority_t) osPriorityNormal,
};

/* Definitions for servoTask (独立驱动舵机, 稳定节拍) */
osThreadId_t servoTaskHandle;
const osThreadAttr_t servoTask_attributes = {
  .name = "servoTask",
  .stack_size = 512,
  .priority = (osPriority_t) osPriorityAboveNormal,
};
/* USER CODE BEGIN PV */

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MPU_Config(void);
static void MX_GPIO_Init(void);
static void MX_I2C1_Init(void);
static void MX_SPI1_Init(void);
static void MX_SPI4_Init(void);
static void MX_TIM2_Init(void);
static void MX_USART3_UART_Init(void);
static void MX_USART2_UART_Init(void);
void StartDefaultTask(void *argument);
void StartServoTask(void *argument);

/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

/* 前向声明: uart2 输出函数 (实现在文件末尾) */
static void uart2_puts(const char *str);
void uart2_printf(const char *fmt, ...);

/* ====== UART2 串口命令接收 (中断方式) ======
 *  原理: HAL_UART_Receive_IT 每收到 1 字节触发回调,
 *        回调中填入行缓冲, 遇到 \r\n 置 uart2_cmd_pending,
 *        主循环检测到标志后解析执行.
 *
 *  支持命令:
 *    CALIB!  → 启动六面加速度校准
 *    POSE!   → 采集当前姿态
 *    GYR!    → 重新校准陀螺仪
 *    MAG!    → 启动磁力计校准
 *    RESET!  → 复位位置
 */
/* ====== 三路舵机控制 (TIM2, 50Hz) ======
 *  0° = 0.5ms(500), 90° = 1.5ms(1500), 最大角度 = 2.5ms(2500) 线性映射
 *
 *  序号  名称    功能     行程   线色  引脚       TIM2
 *  1     TRAY    物料台  270°   红   A0=PA0   CH1
 *  2     ARM     旋臂    180°   黑   A1=PA1   CH2
 *  3     GRIPPER 夹爪    180°   黄   A2=PA2   CH3
 *
 *  UART2 命令:
 *    SERVO <TRAY|ARM|GRIPPER|1|2|3> <deg>      → 平滑定点到 deg
 *    SERVO <sel> SPEED <dps>                   → 该舵机转速 (1~600 °/s)
 *    SERVO <sel> RANGE <mn> <mx>               → 摆动范围
 *    SERVO <sel> ON                            → 开启自动往返摆动
 *    SERVO <sel> OFF                           → 停止/驻留当前位置
 *    SERVO LIST                                 → 列出三路状态
 */
#define SERVO_MIN_US   500
#define SERVO_MAX_US   2500

typedef struct {
    uint32_t          ch;              /* TIM 通道    */
    const char       *name;            /* 名称        */
    int32_t           max_deg;         /* 最大角度    */
    uint8_t           sweep_enabled;   /* 自动摆动使能 */
    int32_t           target_deg;      /* 目标(定点)  */
    int32_t           cur_deg;         /* 当前角度    */
    int32_t           dir;             /* 摆动方向    */
    uint32_t          last_ms;         /* 时间戳      */
    int32_t           sweep_min;       /* 摆动下限    */
    int32_t           sweep_max;       /* 摆动上限    */
    int32_t           speed_dps;       /* 转速 °/s    */
} Servo_t;

#define SERVO_N 3
#define SERVO_SPEED_DEFAULT 160

static Servo_t servo[SERVO_N] = {
    [0] = { TIM_CHANNEL_1, "TRAY",    270, 0,   0,  0,  1, 0,   0, 270, SERVO_SPEED_DEFAULT },
    [1] = { TIM_CHANNEL_2, "ARM",     180, 0,  90, 90,  1, 0,  30, 150, SERVO_SPEED_DEFAULT },
    [2] = { TIM_CHANNEL_3, "GRIPPER", 180, 0,   0,  0,  1, 0,   0, 180, SERVO_SPEED_DEFAULT },
};

/* 设置某路舵机角度 (按该路 max_deg 限幅后写 PWM) */
static void servo_set_deg(Servo_t *s, int32_t deg)
{
    if (deg < 0) deg = 0;
    if (deg > s->max_deg) deg = s->max_deg;
    s->cur_deg = deg;
    uint32_t us = SERVO_MIN_US + (uint32_t)((uint32_t)deg * (SERVO_MAX_US - SERVO_MIN_US) / (uint32_t)s->max_deg);
    __HAL_TIM_SET_COMPARE(&htim2, s->ch, us);
}

/* 舵机周期更新: 遍历三路, 按真实时间限速追踪目标, 恒定角速度, 平滑无卡顿 */
static void servo_update(void)
{
    uint32_t now = HAL_GetTick();
    for (int i = 0; i < SERVO_N; i++) {
        Servo_t *s = &servo[i];
        if (s->last_ms == 0) s->last_ms = now;
        int32_t dt = (int32_t)(now - s->last_ms);
        s->last_ms = now;
        if (dt <= 0) continue;                 /* 防止重复进入 */

        int32_t spd = (s->speed_dps > 0) ? s->speed_dps : SERVO_SPEED_DEFAULT;

        if (s->sweep_enabled) {
            /* ---- 摆动模式: 在 [min,max] 间往复 ---- */
            int32_t delta = (int32_t)(s->dir * spd * dt / 1000);
            if (delta == 0) continue;
            int32_t next = s->cur_deg + delta;
            if (next >= s->sweep_max) {
                next = s->sweep_max;
                s->dir = -1;                   /* 到达上限反向 */
            }
            else if (next <= s->sweep_min) {
                next = s->sweep_min;
                s->dir = 1;                    /* 到达下限反向 */
            }
            servo_set_deg(s, next);
        }
        else {
            /* ---- 定点模式: 限速逼近 target ---- */
            if (s->cur_deg == s->target_deg) continue;
            int32_t err = s->target_deg - s->cur_deg;
            int32_t step = (int32_t)(spd * dt / 1000);
            if (step <= 0) step = 1;
            if (err < 0) {
                if (-err <= step) servo_set_deg(s, s->target_deg);  /* 一步到位 */
                else             servo_set_deg(s, s->cur_deg - step);
            } else {
                if (err <= step)  servo_set_deg(s, s->target_deg);
                else              servo_set_deg(s, s->cur_deg + step);
            }
        }
    }
}

/* 解析舵机选择器: TRAY/ARM/GRIPPER/1/2/3, 成功返回长度 (已指向动作), 失败返回0 */
static int servo_parse_sel(const char *p, Servo_t **out)
{
    if (strncmp(p, "TRAY", 4) == 0)     { *out = &servo[0]; return 4; }
    if (strncmp(p, "ARM",  3) == 0)     { *out = &servo[1]; return 3; }
    if (strncmp(p, "GRIP", 4) == 0)     { *out = &servo[2]; return 4; }
    if (*p >= '1' && *p <= '3')         { *out = &servo[*p - '1']; return 1; }
    return 0;
}

#define UART2_RX_BUF_SIZE   32
static uint8_t  uart2_line_buf[UART2_RX_BUF_SIZE];
static uint8_t  uart2_line_len = 0;

/* 中断接收: HAL_UART_RxCpltCallback 每收到 1 字节处理一次 (非轮询) */
static volatile uint8_t uart2_rx_active = 0;  /* 当前帧是否收到数据 */
static volatile uint8_t uart2_cmd_pending = 0; /* 命令已收到, 待主循环处理 */
static volatile uint8_t uart2_rx_byte = 0;     /* 中断接收缓冲 */

/* UART2 中断接收回调 (每收到1个字节调用一次) */
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART2) {
        /* UART2 = VOF+/调试命令 */
        uint8_t c = uart2_rx_byte;
        uart2_rx_active = 1;

        if (c == '\r' || c == '\n') {
            if (uart2_line_len > 0) {
                uart2_line_buf[uart2_line_len] = '\0';
                uart2_cmd_pending = 1;
            }
        }
        else if ((c == 0x7F || c == 0x08) && uart2_line_len > 0) {
            uart2_line_len--;
        }
        else if (c >= 0x20 && c < 0x7F) {
            if (uart2_line_len < UART2_RX_BUF_SIZE - 1) {
                uart2_line_buf[uart2_line_len++] = c;
            }
        }
        HAL_UART_Receive_IT(&huart2, (uint8_t*)&uart2_rx_byte, 1);
    }
    /* USART3 已改用 DMA 空闲中断接收(见 m5_protocol), 不再逐字节回调 */
}

/* UART 错误恢复: 一次 framing/overrun 错误会让 HAL 中止接收并永久失聪。
 * 清标志并重启接收 (USART2 中断 / USART3 DMA 空闲接收)。 */
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART2) {
        __HAL_UART_CLEAR_FLAG(huart, UART_CLEAR_OREF | UART_CLEAR_FEF | UART_CLEAR_NEF);
        HAL_UART_Receive_IT(&huart2, (uint8_t*)&uart2_rx_byte, 1);
    } else if (huart->Instance == USART3) {
        dma_uart_irq(huart);
    }
}

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MPU Configuration--------------------------------------------------------*/
  MPU_Config();

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_I2C1_Init();
  MX_SPI1_Init();
  MX_SPI4_Init();
  MX_TIM2_Init();
  MX_USART3_UART_Init();
  MX_USART2_UART_Init();
  /* USER CODE BEGIN 2 */

  /* 启动 USART2 中断接收 (1字节, 回调中处理命令) */
  HAL_UART_Receive_IT(&huart2, (uint8_t*)&uart2_rx_byte, 1);

  /* USER CODE END 2 */

  /* Init scheduler */
  osKernelInitialize();

  /* USER CODE BEGIN RTOS_MUTEX */
  /* add mutexes, ... */
  /* USER CODE END RTOS_MUTEX */

  /* USER CODE BEGIN RTOS_SEMAPHORES */
  /* add semaphores, ... */
  /* USER CODE END RTOS_SEMAPHORES */

  /* USER CODE BEGIN RTOS_TIMERS */
  /* start timers, add new ones, ... */
  /* USER CODE END RTOS_TIMERS */

  /* USER CODE BEGIN RTOS_QUEUES */
  /* add queues, ... */
  /* USER CODE END RTOS_QUEUES */

  /* Create the thread(s) */
  /* creation of defaultTask */
  defaultTaskHandle = osThreadNew(StartDefaultTask, NULL, &defaultTask_attributes);

  /* 创建独立舵机驱动线程 (稳定节拍) */
  servoTaskHandle = osThreadNew(StartServoTask, NULL, &servoTask_attributes);

  /* USER CODE BEGIN RTOS_THREADS */
  /* add threads, ... */
  /* USER CODE END RTOS_THREADS */

  /* USER CODE BEGIN RTOS_EVENTS */
  /* add events, ... */
  /* USER CODE END RTOS_EVENTS */

  /* Start scheduler */
  osKernelStart();

  /* We should never get here as control is now taken by the scheduler */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
  }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Supply configuration update enable
  */
  HAL_PWREx_ConfigSupply(PWR_LDO_SUPPLY);

  /** Configure the main internal regulator output voltage
  */
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE0);

  while(!__HAL_PWR_GET_FLAG(PWR_FLAG_VOSRDY)) {}

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_DIV1;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
  RCC_OscInitStruct.PLL.PLLM = 4;
  RCC_OscInitStruct.PLL.PLLN = 60;
  RCC_OscInitStruct.PLL.PLLP = 2;
  RCC_OscInitStruct.PLL.PLLQ = 5;
  RCC_OscInitStruct.PLL.PLLR = 2;
  RCC_OscInitStruct.PLL.PLLRGE = RCC_PLL1VCIRANGE_3;
  RCC_OscInitStruct.PLL.PLLVCOSEL = RCC_PLL1VCOWIDE;
  RCC_OscInitStruct.PLL.PLLFRACN = 0;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2
                              |RCC_CLOCKTYPE_D3PCLK1|RCC_CLOCKTYPE_D1PCLK1;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.SYSCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB3CLKDivider = RCC_APB3_DIV2;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_APB1_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_APB2_DIV2;
  RCC_ClkInitStruct.APB4CLKDivider = RCC_APB4_DIV2;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_4) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure the FDCAN kernel clock (PLL1Q = 192MHz) */
  RCC_PeriphCLKInitTypeDef PeriphClkInitStruct = {0};
  PeriphClkInitStruct.PeriphClockSelection = RCC_PERIPHCLK_FDCAN;
  PeriphClkInitStruct.FdcanClockSelection = RCC_FDCANCLKSOURCE_PLL;
  if (HAL_RCCEx_PeriphCLKConfig(&PeriphClkInitStruct) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief I2C1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_I2C1_Init(void)
{

  /* USER CODE BEGIN I2C1_Init 0 */

  /* USER CODE END I2C1_Init 0 */

  /* USER CODE BEGIN I2C1_Init 1 */

  /* USER CODE END I2C1_Init 1 */
  hi2c1.Instance = I2C1;
  hi2c1.Init.Timing = 0x307075B1;
  hi2c1.Init.OwnAddress1 = 0;
  hi2c1.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
  hi2c1.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
  hi2c1.Init.OwnAddress2 = 0;
  hi2c1.Init.OwnAddress2Masks = I2C_OA2_NOMASK;
  hi2c1.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
  hi2c1.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
  if (HAL_I2C_Init(&hi2c1) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Analogue filter
  */
  if (HAL_I2CEx_ConfigAnalogFilter(&hi2c1, I2C_ANALOGFILTER_ENABLE) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Digital filter
  */
  if (HAL_I2CEx_ConfigDigitalFilter(&hi2c1, 0) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN I2C1_Init 2 */

  /* USER CODE END I2C1_Init 2 */

}

/**
  * @brief SPI1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_SPI1_Init(void)
{

  /* USER CODE BEGIN SPI1_Init 0 */

  /* USER CODE END SPI1_Init 0 */

  /* USER CODE BEGIN SPI1_Init 1 */

  /* USER CODE END SPI1_Init 1 */
  /* SPI1 parameter configuration*/
  hspi1.Instance = SPI1;
  hspi1.Init.Mode = SPI_MODE_MASTER;
  hspi1.Init.Direction = SPI_DIRECTION_2LINES;
  hspi1.Init.DataSize = SPI_DATASIZE_8BIT;
  hspi1.Init.CLKPolarity = SPI_POLARITY_LOW;
  hspi1.Init.CLKPhase = SPI_PHASE_1EDGE;
  hspi1.Init.NSS = SPI_NSS_SOFT;
  hspi1.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_32;
  hspi1.Init.FirstBit = SPI_FIRSTBIT_MSB;
  hspi1.Init.TIMode = SPI_TIMODE_DISABLE;
  hspi1.Init.CRCCalculation = SPI_CRCCALCULATION_DISABLE;
  hspi1.Init.CRCPolynomial = 0x0;
  hspi1.Init.NSSPMode = SPI_NSS_PULSE_ENABLE;
  hspi1.Init.NSSPolarity = SPI_NSS_POLARITY_LOW;
  hspi1.Init.FifoThreshold = SPI_FIFO_THRESHOLD_01DATA;
  hspi1.Init.TxCRCInitializationPattern = SPI_CRC_INITIALIZATION_ALL_ZERO_PATTERN;
  hspi1.Init.RxCRCInitializationPattern = SPI_CRC_INITIALIZATION_ALL_ZERO_PATTERN;
  hspi1.Init.MasterSSIdleness = SPI_MASTER_SS_IDLENESS_00CYCLE;
  hspi1.Init.MasterInterDataIdleness = SPI_MASTER_INTERDATA_IDLENESS_00CYCLE;
  hspi1.Init.MasterReceiverAutoSusp = SPI_MASTER_RX_AUTOSUSP_DISABLE;
  hspi1.Init.MasterKeepIOState = SPI_MASTER_KEEP_IO_STATE_DISABLE;
  hspi1.Init.IOSwap = SPI_IO_SWAP_DISABLE;
  if (HAL_SPI_Init(&hspi1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN SPI1_Init 2 */

  /* USER CODE END SPI1_Init 2 */

}

/**
  * @brief SPI4 Initialization Function
  * @param None
  * @retval None
  */
static void MX_SPI4_Init(void)
{

  /* USER CODE BEGIN SPI4_Init 0 */

  /* USER CODE END SPI4_Init 0 */

  /* USER CODE BEGIN SPI4_Init 1 */

  /* USER CODE END SPI4_Init 1 */
  /* SPI4 parameter configuration*/
  hspi4.Instance = SPI4;
  hspi4.Init.Mode = SPI_MODE_MASTER;
  hspi4.Init.Direction = SPI_DIRECTION_2LINES;
  hspi4.Init.DataSize = SPI_DATASIZE_8BIT;
  hspi4.Init.CLKPolarity = SPI_POLARITY_HIGH;
  hspi4.Init.CLKPhase = SPI_PHASE_2EDGE;
  hspi4.Init.NSS = SPI_NSS_SOFT;
  hspi4.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_64;
  hspi4.Init.FirstBit = SPI_FIRSTBIT_MSB;
  hspi4.Init.TIMode = SPI_TIMODE_DISABLE;
  hspi4.Init.CRCCalculation = SPI_CRCCALCULATION_DISABLE;
  hspi4.Init.CRCPolynomial = 0x0;
  hspi4.Init.NSSPMode = SPI_NSS_PULSE_DISABLE;
  hspi4.Init.NSSPolarity = SPI_NSS_POLARITY_LOW;
  hspi4.Init.FifoThreshold = SPI_FIFO_THRESHOLD_01DATA;
  hspi4.Init.TxCRCInitializationPattern = SPI_CRC_INITIALIZATION_ALL_ZERO_PATTERN;
  hspi4.Init.RxCRCInitializationPattern = SPI_CRC_INITIALIZATION_ALL_ZERO_PATTERN;
  hspi4.Init.MasterSSIdleness = SPI_MASTER_SS_IDLENESS_00CYCLE;
  hspi4.Init.MasterInterDataIdleness = SPI_MASTER_INTERDATA_IDLENESS_00CYCLE;
  hspi4.Init.MasterReceiverAutoSusp = SPI_MASTER_RX_AUTOSUSP_DISABLE;
  hspi4.Init.MasterKeepIOState = SPI_MASTER_KEEP_IO_STATE_DISABLE;
  hspi4.Init.IOSwap = SPI_IO_SWAP_DISABLE;
  if (HAL_SPI_Init(&hspi4) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN SPI4_Init 2 */

  /* USER CODE END SPI4_Init 2 */

}

/**
  * @brief TIM2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM2_Init(void)
{

  /* USER CODE BEGIN TIM2_Init 0 */

  /* USER CODE END TIM2_Init 0 */

  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};

  /* USER CODE BEGIN TIM2_Init 1 */

  /* USER CODE END TIM2_Init 1 */
  htim2.Instance = TIM2;
  htim2.Init.Prescaler = 239;
  htim2.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim2.Init.Period = 19999;
  htim2.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim2.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_PWM_Init(&htim2) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim2, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 1500;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  if (HAL_TIM_PWM_ConfigChannel(&htim2, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim2, &sConfigOC, TIM_CHANNEL_2) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.Pulse = 0;
  if (HAL_TIM_PWM_ConfigChannel(&htim2, &sConfigOC, TIM_CHANNEL_3) != HAL_OK)
  {
    Error_Handler();
  }
  /* 舵机 MG996R @ PA3 = TIM2_CH4, 初始居中 90° (1.5ms) */
  sConfigOC.Pulse = 1500;
  if (HAL_TIM_PWM_ConfigChannel(&htim2, &sConfigOC, TIM_CHANNEL_4) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM2_Init 2 */

  /* USER CODE END TIM2_Init 2 */
  HAL_TIM_MspPostInit(&htim2);

}

/**
  * @brief USART3 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART3_UART_Init(void)
{

  /* USER CODE BEGIN USART3_Init 0 */

  /* USER CODE END USART3_Init 0 */

  /* USER CODE BEGIN USART3_Init 1 */

  /* USER CODE END USART3_Init 1 */
  huart3.Instance = USART3;
  huart3.Init.BaudRate = 115200;
  huart3.Init.WordLength = UART_WORDLENGTH_8B;
  huart3.Init.StopBits = UART_STOPBITS_1;
  huart3.Init.Parity = UART_PARITY_NONE;
  huart3.Init.Mode = UART_MODE_TX_RX;
  huart3.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart3.Init.OverSampling = UART_OVERSAMPLING_16;
  huart3.Init.OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE;
  huart3.Init.ClockPrescaler = UART_PRESCALER_DIV1;
  huart3.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;
  if (HAL_UART_Init(&huart3) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_SetTxFifoThreshold(&huart3, UART_TXFIFO_THRESHOLD_1_8) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_SetRxFifoThreshold(&huart3, UART_RXFIFO_THRESHOLD_1_8) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_DisableFifoMode(&huart3) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART3_Init 2 */

  /* USER CODE END USART3_Init 2 */

}

/**
  * @brief USART2 Initialization Function (PD5=TX, PD6=RX, AF7, 115200-8N1)
  *        VOFA+ 上位机调参 + 姿态数据输出共用串口
  * @param None
  * @retval None
  */
static void MX_USART2_UART_Init(void)
{
  huart2.Instance = USART2;
  huart2.Init.BaudRate = 115200;
  huart2.Init.WordLength = UART_WORDLENGTH_8B;
  huart2.Init.StopBits = UART_STOPBITS_1;
  huart2.Init.Parity = UART_PARITY_NONE;
  huart2.Init.Mode = UART_MODE_TX_RX;
  huart2.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart2.Init.OverSampling = UART_OVERSAMPLING_16;
  huart2.Init.OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE;
  huart2.Init.ClockPrescaler = UART_PRESCALER_DIV1;
  huart2.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;
  if (HAL_UART_Init(&huart2) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_SetTxFifoThreshold(&huart2, UART_TXFIFO_THRESHOLD_1_8) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_SetRxFifoThreshold(&huart2, UART_RXFIFO_THRESHOLD_1_8) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_DisableFifoMode(&huart2) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};
  /* USER CODE BEGIN MX_GPIO_Init_1 */

  /* USER CODE END MX_GPIO_Init_1 */

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOE_CLK_ENABLE();
  __HAL_RCC_GPIOH_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();
  __HAL_RCC_GPIOD_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOE, GPIO_PIN_4, GPIO_PIN_RESET);

  /* AK09911C: PE0=CAD, PE1=RST(active low) */
  HAL_GPIO_WritePin(GPIOE, GPIO_PIN_0, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(GPIOE, GPIO_PIN_1, GPIO_PIN_SET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOC, GPIO_PIN_4, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_0|GPIO_PIN_14, GPIO_PIN_RESET);

  /*Configure GPIO pin : PE4 */
  GPIO_InitStruct.Pin = GPIO_PIN_4;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOE, &GPIO_InitStruct);

  /* AK09911C: PE0=CAD, PE1=RST */
  GPIO_InitStruct.Pin = GPIO_PIN_0|GPIO_PIN_1;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOE, &GPIO_InitStruct);

  /*Configure GPIO pin : PA4 */
  GPIO_InitStruct.Pin = GPIO_PIN_4;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /*Configure GPIO pin : PC4 */
  GPIO_InitStruct.Pin = GPIO_PIN_4;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

  /*Configure GPIO pins : PB0 PB14 */
  GPIO_InitStruct.Pin = GPIO_PIN_0|GPIO_PIN_14;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /* USER CODE BEGIN MX_GPIO_Init_2 */
  /* KEY 按键: PE13=U20, PE15=U19, 外部10K上拉到3.3V */
  GPIO_InitStruct.Pin = GPIO_PIN_13 | GPIO_PIN_15;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOE, &GPIO_InitStruct);
  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */
/* uart2_printf - 通过 USART2 (PD5=TX, PD6=RX, 115200-8N1) 输出
 * VOFA+ 上位机调参 + 姿态数据 共用此串口。
 * debug_printf 为其别名 (chassis_control.c 等模块引用)。 */
void uart2_printf(const char *fmt, ...)
{
    char buf[256];
    va_list args;
    va_start(args, fmt);
    int len = vsnprintf(buf, sizeof(buf), fmt, args);
    va_end(args);
    if (len < 0) return;
    if (len >= (int)sizeof(buf)) len = (int)sizeof(buf) - 1;  /* 截断时防止 buf[len] 越界 */
    HAL_UART_Transmit(&huart2, (uint8_t *)buf, (uint16_t)len, 100);
}

void debug_printf(const char *fmt, ...) __attribute__((alias("uart2_printf")));

static void uart2_puts(const char *str)
{
    HAL_UART_Transmit(&huart2, (uint8_t *)str, strlen(str), 100);
}

/* ====== 4轮上电自检 (Power-On Self-Test) ======
 * 上电后先发送 E_STOP 清除 (ID=0x400, Byte0=0x00) 解锁四板故障锁存,
 * 等待节点上线后, 4 轮同速前进 1.5s、后退 1.5s (共 3s), 结束后自动停车。
 * 由主循环周期驱动 (非阻塞), 传感器融合/UART 照常运行。 */
#define POST_SPEED_MM_S   150    /* 自检线速度 (mm/s) */
#define POST_HALF_MS      1500   /* 单程时长, 前进+后退共 3s */
#define POST_CLEAR_MS     500    /* 清除 E_STOP 后等待节点上线的时长 */

typedef enum { POST_CLEAR, POST_FWD, POST_REV, POST_DONE } post_phase_t;
static post_phase_t g_post_phase = POST_CLEAR;
static uint32_t     g_post_t0 = 0;

static void post_4wheel_update(void)
{
    uint32_t now = HAL_GetTick();
    switch (g_post_phase) {
    case POST_CLEAR:
        if (g_post_t0 == 0) {
            g_post_t0 = now;
            /* 第一次发速度指令前, 先清除 E_STOP 解锁四板故障锁存 */
            chassis_clear_fault();
            uart2_puts("[POST] E_STOP clear sent, wait nodes online...\r\n");
        }
        if ((int32_t)(now - g_post_t0) >= POST_CLEAR_MS) {
            g_post_t0 = now;
            g_post_phase = POST_FWD;
            uart2_puts("[POST] forward\r\n");
        }
        break;
    case POST_FWD:
        chassis_set_velocity(POST_SPEED_MM_S, 0, 0);
        if ((int32_t)(now - g_post_t0) >= POST_HALF_MS) {
            g_post_t0 = now;
            g_post_phase = POST_REV;
            uart2_puts("[POST] reverse\r\n");
        }
        break;
    case POST_REV:
        chassis_set_velocity(-POST_SPEED_MM_S, 0, 0);
        if ((int32_t)(now - g_post_t0) >= POST_HALF_MS) {
            chassis_stop();
            g_post_phase = POST_DONE;
            uart2_puts("[POST] self-test done (3s)\r\n");
        }
        break;
    default:
        break;
    }
}

/* ====== 臂轴 (X28S伸缩 + 丝杆) 上电来回自检 (位置模式往返) ======
 * 与 4 轮自检并行: 使能 → 伸出 (+行程) → 缩回 (回原点) → 结束。
 * 行程/方向为保守默认值, 现场接线后需按实际标定一次。 */
#define ARM_ENABLE_MS          300    /* 等待节点上线 + 使能时长 */
#define ARM_TRAVEL_MS          1500   /* 单程往返驻留时长 */
#define X28S_SELFTEST_RPM      60U    /* X28S 自检转速 (RPM) */
#define X28S_SELFTEST_PULSES   3200   /* X28S 往返脉冲 (16细分=3200/圈 → 1圈) */
#define SCREW_SELFTEST_COUNTS  20480  /* 丝杆往返计数 (2048 counts/mm → 10mm) */

typedef enum { ARM_ENABLE, ARM_EXTEND, ARM_RETRACT, ARM_DONE } post_arm_phase_t;
static post_arm_phase_t g_post_arm_phase = ARM_ENABLE;
static uint32_t g_post_arm_t0 = 0;
static int32_t  g_screw_p0 = 0;
static int      g_screw_ok = 0;

static void post_arm_update(void)
{
    uint32_t now = HAL_GetTick();
    switch (g_post_arm_phase) {
    case ARM_ENABLE:
        if (g_post_arm_t0 == 0) {
            g_post_arm_t0 = now;
            uart2_puts("[POST] arm wait nodes...\r\n");
        }
        if ((int32_t)(now - g_post_arm_t0) >= ARM_ENABLE_MS) {
            g_post_arm_t0 = now;
            x28s_enable(1);                                    /* X28S 使能(锁轴) */
            g_screw_ok = chassis_screw_get_pos(&g_screw_p0);   /* 捕获丝杆当前位 */
            x28s_position(0x00, X28S_SELFTEST_RPM, (int32_t)X28S_SELFTEST_PULSES);  /* CW 伸出 */
            if (g_screw_ok) chassis_screw_pos(g_screw_p0 + SCREW_SELFTEST_COUNTS, 0);
            else uart2_puts("[POST] screw offline, skip screw self-test\r\n");
            g_post_arm_phase = ARM_EXTEND;
            uart2_puts("[POST] arm extend\r\n");
        }
        break;
    case ARM_EXTEND:
        if ((int32_t)(now - g_post_arm_t0) >= ARM_TRAVEL_MS) {
            g_post_arm_t0 = now;
            x28s_position(0x01, X28S_SELFTEST_RPM, (int32_t)X28S_SELFTEST_PULSES);  /* CCW 缩回 */
            if (g_screw_ok) chassis_screw_pos(g_screw_p0, 0);
            g_post_arm_phase = ARM_RETRACT;
            uart2_puts("[POST] arm retract\r\n");
        }
        break;
    case ARM_RETRACT:
        if ((int32_t)(now - g_post_arm_t0) >= ARM_TRAVEL_MS) {
            x28s_stop();
            g_post_arm_phase = ARM_DONE;
            uart2_puts("[POST] arm self-test done\r\n");
        }
        break;
    default:
        break;
    }
}

/* USER CODE END 4 */

/* USER CODE BEGIN Header_StartDefaultTask */
/**
  * @brief  Function implementing the defaultTask thread.
  * @param  argument: Not used
  * @retval None
  */
/* USER CODE END Header_StartDefaultTask */
void StartDefaultTask(void *argument)
{
  /* USER CODE BEGIN 5 */

  /* 舵机 PWM 启动 */
  HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_1);
  HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_2);
  HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_3);
  HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_4);   /* CH4 保留备用 (当前三路舵机用 CH1/2/3) */
  for (int i = 0; i < SERVO_N; i++) {
      servo[i].target_deg = servo[i].cur_deg;  /* 上电定点在安全位 */
      servo_set_deg(&servo[i], servo[i].cur_deg);  /* 写死第一帧脉冲 */
  }
  uart2_puts("Servo: 3ch ready (TRAY@CH1/ARM@CH2/GRIPPER@CH3), SERVO LIST to view\r\n");

  /* ICM20602 CS 拉高 (SPI1, PC4) */
  HAL_GPIO_WritePin(ICM20602_CS_GPIO_Port, ICM20602_CS_Pin, GPIO_PIN_SET);

  /* ---- 修正 SPI1 为 Mode3 + 极低速 ---- */
  hspi1.Init.CLKPolarity       = SPI_POLARITY_HIGH;
  hspi1.Init.CLKPhase          = SPI_PHASE_2EDGE;
  hspi1.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_256;
  HAL_SPI_Init(&hspi1);

  /* ---- AK09911C 上电复位 (PE0=CAD, PE1=RST) ---- */
  HAL_GPIO_WritePin(GPIOE, GPIO_PIN_1, GPIO_PIN_RESET);  /* RST=0 */
  HAL_Delay(1);
  HAL_GPIO_WritePin(GPIOE, GPIO_PIN_1, GPIO_PIN_SET);    /* RST=1 */
  HAL_Delay(10);  /* 等AK09911C启动 */

  /* ---- I2C 总线扫描 ---- */
  {
    uart2_puts("I2C1 scan:");
    for (uint8_t addr = 1; addr < 128; addr++) {
      if (HAL_I2C_IsDeviceReady(&hi2c1, (addr << 1), 1, 10) == HAL_OK) {
        uart2_printf(" 0x%02X", addr);
      }
    }
    uart2_puts("\r\n");
  }

  /* ---- 初始化运动跟踪 (ICM20602 + AK09911C + Mahony融合) ---- */
  motion_tracker_init();

  /* ---- 初始化 CAN 底盘控制 (FDCAN2 PB12/PB13 -> 4x N32G452) ---- */
  debug_printf("[CAN] Chassis control init...\r\n");
  chassis_control_init(&hfdcan2);
  debug_printf("[CAN] Chassis control ready\r\n");
  pose_controller_init();

  /* ---- 初始化 M5 串口通信 (UART3: PB10=TX, PB11=RX, 115200-8N1) ---- */
  debug_printf("[M5] Protocol init on UART3...\r\n");
  m5_protocol_init(&huart3);
  debug_printf("[M5] Protocol ready\r\n");

  /* 磁力计硬铁校准已跳过 (需要旋转设备, 插线时不便) */
  /* 需要时调用: motion_tracker_calibrate_mag(); */

  uart2_puts("Motion Tracker Ready\r\n");
  uart2_puts("----------------------------------------\r\n");

  uart2_puts("UART2 CMD: CALIB! POSE! GYR! MAG! RESET! GOTO x y [yaw] SERVO <TRAY|ARM|GRIPPER|1|2|3> <deg|SPEED n|RANGE a b|ON|OFF> SERVO LIST STOP!\r\n");

  {
    uart2_puts("Enter main loop\r\n");

    uart2_puts("Pure INS mode: X(mm),Y(mm),Yaw(deg) @ 50Hz\r\n");

    for(;;)
    {
      motion_tracker_update();

      /* ====== 处理 USART2 中断接收的命令 ====== */
      if (uart2_cmd_pending) {
          uart2_cmd_pending = 0;
          const char *reply = NULL;

          if (strcmp((const char*)uart2_line_buf, "CALIB!") == 0) {
              reply = "\r\n[CAL] Start 6-face accel calibration\r\n";
              motion_tracker_start_calibration();
          }
          else if (strcmp((const char*)uart2_line_buf, "POSE!") == 0) {
              /* calib_capture_auto_pose() 内部已有详细状态输出, 不再重复打印 */
              motion_tracker_capture_auto_pose();
          }
          else if (strcmp((const char*)uart2_line_buf, "GYR!") == 0) {
              reply = "\r\n[GYR] Gyro recalibrate\r\n";
              motion_tracker_recalibrate_gyro();
          }
          else if (strcmp((const char*)uart2_line_buf, "MAG!") == 0) {
              reply = "\r\n[MAG] Mag calibrate start\r\n";
              motion_tracker_calibrate_mag();
          }
          else if (strcmp((const char*)uart2_line_buf, "RESET!") == 0) {
              reply = "\r\n[CMD] Position reset\r\n";
              motion_tracker_reset_position();
          }
          else if (strncmp((const char*)uart2_line_buf, "GOTO ", 5) == 0) {
              float gx=0, gy=0, ga=0;
              if (sscanf((const char*)uart2_line_buf, "GOTO %f %f %f", &gx, &gy, &ga) >= 2) {
                  pose_ctrl_goto(gx, gy, ga);
                  char rbuf[64];
                  snprintf(rbuf, sizeof(rbuf), "\r\n[GOTO] target (%.2f, %.2f, %.1f°)\r\n", gx, gy, ga);
                  uart2_puts(rbuf);
              } else {
                  uart2_puts("\r\n[GOTO] format: GOTO x y [yaw]\r\n");
              }
          }
          else if (strncmp((const char*)uart2_line_buf, "SERVO", 5) == 0) {
              if (strncmp((const char*)uart2_line_buf, "SERVO LIST", 10) == 0) {
                  char rr[192];
                  snprintf(rr, sizeof(rr),
                      "\r\n[SERVO] %s(%.0f°) | %s(%.0f°) | %s(%.0f°)   max: %d/%d/%d\r\n",
                      servo[0].name, (double)servo[0].cur_deg,
                      servo[1].name, (double)servo[1].cur_deg,
                      servo[2].name, (double)servo[2].cur_deg,
                      (int)servo[0].max_deg, (int)servo[1].max_deg, (int)servo[2].max_deg);
                  reply = rr;
              }
              else {
                  const char *p = (const char*)uart2_line_buf + 5;
                  while (*p == ' ' || *p == '\t') p++;
                  Servo_t *s = NULL;
                  int tok = servo_parse_sel(p, &s);
                  if (tok == 0 || s == NULL) {
                      reply = "\r\n[SERVO] usage: SERVO <TRAY|ARM|GRIPPER|1|2|3> <deg|SPEED n|RANGE a b|ON|OFF> ; SERVO LIST\r\n";
                  }
                  else {
                      const char *a = p + tok;
                      while (*a == ' ' || *a == '\t') a++;
                      char rr[112];
                      if (strncmp(a, "ON", 2) == 0) {
                          s->sweep_enabled = 1;
                          s->dir = 1;
                          snprintf(rr, sizeof(rr), "\r\n[SERVO] %s Sweep ON (%d°~%d°)\r\n", s->name, (int)s->sweep_min, (int)s->sweep_max);
                          reply = rr;
                      }
                      else if (strncmp(a, "SPEED", 5) == 0) {
                          int spd = 0;
                          if (sscanf(a, "SPEED %d", &spd) == 1 && spd >= 1 && spd <= 600) {
                              s->speed_dps = spd;
                              snprintf(rr, sizeof(rr), "\r\n[SERVO] %s Speed=%d°/s\r\n", s->name, spd);
                              reply = rr;
                          } else {
                              reply = "\r\n[SERVO] SPEED range: 1~600 deg/s\r\n";
                          }
                      }
                      else if (strncmp(a, "RANGE", 5) == 0) {
                          int mn = 0, mx = 0;
                          if (sscanf(a, "RANGE %d %d", &mn, &mx) == 2
                              && mn >= 0 && mx <= s->max_deg && mn < mx) {
                              s->sweep_min = mn;
                              s->sweep_max = mx;
                              if (s->sweep_enabled) { s->cur_deg = mn; s->dir = 1; }
                              snprintf(rr, sizeof(rr), "\r\n[SERVO] %s Range=%d°~%d°\r\n", s->name, mn, mx);
                              reply = rr;
                          } else {
                              snprintf(rr, sizeof(rr), "\r\n[SERVO] RANGE: 0~%d, min<max\r\n", (int)s->max_deg);
                              reply = rr;
                          }
                      }
                      else if (strncmp(a, "OFF", 3) == 0) {
                          s->sweep_enabled = 0;
                          s->target_deg    = s->cur_deg;
                          snprintf(rr, sizeof(rr), "\r\n[SERVO] %s Stopped\r\n", s->name);
                          reply = rr;
                      }
                      else {
                          /* SERVO <sel> <deg> → 平滑定点 */
                          int deg = -1;
                          if (sscanf(a, "%d", &deg) == 1 && deg >= 0 && deg <= s->max_deg) {
                              s->sweep_enabled = 0;
                              s->target_deg    = deg;
                              snprintf(rr, sizeof(rr), "\r\n[SERVO] %s target=%d°\r\n", s->name, deg);
                              reply = rr;
                          }
                          else {
                              snprintf(rr, sizeof(rr), "\r\n[SERVO] %s angle range: 0~%d°\r\n", s->name, (int)s->max_deg);
                              reply = rr;
                          }
                      }
                  }
              }
          }
          else if (strcmp((const char*)uart2_line_buf, "STOP!") == 0) {
              pose_ctrl_cancel();
              reply = "\r\n[STOP] Cancelled\r\n";
          }
          else {
              reply = "\r\n[CMD] Unknown command\r\n";
          }

          if (reply) uart2_puts(reply);
          uart2_line_len = 0;
      }

      /* ====== VOFA+ 输出 (50Hz) ======
       * 纯惯导方案: ICM20602 + AK09911C + Madgwick + ZUPT
       * 格式: [RX] X(mm),Y(mm),Yaw(°)
       * [RX]=* 表示当前帧收到了串口数据
       */
      {
        const motion_data_t *md = motion_tracker_get_data();
        char buf[32];
        int n;
        if (uart2_rx_active) {
          n = snprintf(buf, sizeof(buf),
                       "*%.1f,%.1f,%.1f\r\n",
                       md->KX * 1000.0f, md->KY * 1000.0f,
                       md->Y);
          uart2_rx_active = 0;
        } else {
          n = snprintf(buf, sizeof(buf),
                       " %.1f,%.1f,%.1f\r\n",
                       md->KX * 1000.0f, md->KY * 1000.0f,
                       md->Y);
        }
        HAL_UART_Transmit(&huart2, (uint8_t*)buf, n, 10);
      }

      /* PE13/PE15 按键处理 (注意: 接线 PE13→PE15, PE15→PE13) */
      {
        static uint8_t b13_was = 0, b15_was = 0;
        uint8_t b13 = (HAL_GPIO_ReadPin(GPIOE, GPIO_PIN_13) == GPIO_PIN_RESET);
        uint8_t b15 = (HAL_GPIO_ReadPin(GPIOE, GPIO_PIN_15) == GPIO_PIN_RESET);

        if (b13 && !b13_was) {
          uart2_puts("[KEY] PE13: reset yaw & position = 0\r\n");
          motion_tracker_reset_attitude();
          motion_tracker_reset_position();
        }
        if (b15 && !b15_was) {
          uart2_puts("[KEY] PE15: recalibrate gyro\r\n");
          motion_tracker_recalibrate_gyro();
        }
        b13_was = b13; b15_was = b15;
      }

      /* ====== 4轮上电自检 (前进/后退各1.5s, 共3s) ====== */
      post_4wheel_update();

      /* ====== 臂轴上电自检 (X28S伸缩 + 丝杆, 位置模式往返) ====== */
      post_arm_update();

      /* CAN 底盘控制周期调度 (同步/心跳/速度下发) */
      chassis_control_update();

      /* 闭环位姿控制器 (GOTO x y yaw) */
      pose_controller_update();

      /* 舵机 MG996R 由独立 servoTask 线程驱动 (稳定节拍) */

      /* M5 串口通信 (MOVE 指令接收 + POS 位置上报) */
      m5_protocol_update();

      /* 轮式里程计 → IMU 融合: 每帧读取 N32 编码器速度 */
      {
        int32_t pps[4];
        int online = chassis_get_wheel_pps(pps);
        float vx_b=0, vy_b=0, wz_b=0;
        if (online >= 1) {
          chassis_mecanum_forward(pps, &vx_b, &vy_b, &wz_b);
        }
        motion_tracker_feed_odom(vx_b, vy_b, wz_b, online >= 2);
      }

      osDelay(20);
    }
  }
  /* USER CODE END 5 */
}

/* 独立舵机驱动线程: 稳定节拍运行, 不受主循环阻塞影响 */
void StartServoTask(void *argument)
{
  /* 等一下主线程完成 PWM 初始化 */
  osDelay(100);

  for (;;)
  {
    servo_update();       /* 按真实时间推进角度 (恒定角速度) */
    osDelay(20);          /* 固定 20ms 周期 */
  }
}

 /* MPU Configuration */

void MPU_Config(void)
{
  MPU_Region_InitTypeDef MPU_InitStruct = {0};

  /* Disables the MPU */
  HAL_MPU_Disable();

  /*
   * H750 内存区域 MPU 配置：
   *   Region 0: 0x00000000, 64KB  — ITCM (WT, 不共享, 可执行)
   *   Region 1: 0x20000000, 128KB — DTCM/SRAM (WBWA, 可执行)
   *   Region 2: 0x24000000, 512KB — AXI SRAM (WBWA, 大缓冲区)
   *   Region 3: 0x30000000, 128KB — SRAM3/SRAM4 (WBWA)
   *   Region 4: 0x40000000, 512MB — 外设 (NON-CACHE, 强烈有序)
   *   Region 5: 0x90000000, 8MB   — QSPI Flash (WT, 可执行)
   */
  const uint32_t NO_CACHE = MPU_ACCESS_NOT_CACHEABLE;
  const uint32_t NOT_BUF  = MPU_ACCESS_NOT_BUFFERABLE;
  const uint32_t WBWA     = MPU_ACCESS_BUFFERABLE;

  /* Region 0: ITCM (0x00000000, 64KB) */
  MPU_InitStruct.Enable           = MPU_REGION_ENABLE;
  MPU_InitStruct.Number           = MPU_REGION_NUMBER0;
  MPU_InitStruct.BaseAddress      = 0x00000000;
  MPU_InitStruct.Size             = MPU_REGION_SIZE_64KB;
  MPU_InitStruct.SubRegionDisable = 0x00;
  MPU_InitStruct.TypeExtField     = MPU_TEX_LEVEL1;
  MPU_InitStruct.AccessPermission = MPU_REGION_PRIV_RO_URO;
  MPU_InitStruct.DisableExec      = MPU_INSTRUCTION_ACCESS_ENABLE;
  MPU_InitStruct.IsShareable      = MPU_ACCESS_NOT_SHAREABLE;
  MPU_InitStruct.IsCacheable      = MPU_ACCESS_CACHEABLE;
  MPU_InitStruct.IsBufferable     = NOT_BUF;
  HAL_MPU_ConfigRegion(&MPU_InitStruct);

  /* Region 1: DTCM (0x20000000, 128KB, WBWA) */
  MPU_InitStruct.Number           = MPU_REGION_NUMBER1;
  MPU_InitStruct.BaseAddress      = 0x20000000;
  MPU_InitStruct.Size             = MPU_REGION_SIZE_128KB;
  MPU_InitStruct.AccessPermission = MPU_REGION_FULL_ACCESS;
  MPU_InitStruct.DisableExec      = MPU_INSTRUCTION_ACCESS_ENABLE;
  MPU_InitStruct.IsCacheable      = MPU_ACCESS_CACHEABLE;
  MPU_InitStruct.IsBufferable     = WBWA;
  HAL_MPU_ConfigRegion(&MPU_InitStruct);

  /* Region 2: AXI SRAM (0x24000000, 512KB, WBWA) */
  MPU_InitStruct.Number           = MPU_REGION_NUMBER2;
  MPU_InitStruct.BaseAddress      = 0x24000000;
  MPU_InitStruct.Size             = MPU_REGION_SIZE_512KB;
  MPU_InitStruct.AccessPermission = MPU_REGION_FULL_ACCESS;
  MPU_InitStruct.DisableExec      = MPU_INSTRUCTION_ACCESS_ENABLE;
  MPU_InitStruct.IsCacheable      = MPU_ACCESS_CACHEABLE;
  MPU_InitStruct.IsBufferable     = WBWA;
  HAL_MPU_ConfigRegion(&MPU_InitStruct);

  /* Region 3: SRAM3/4 (0x30000000, 128KB, WBWA) */
  MPU_InitStruct.Number           = MPU_REGION_NUMBER3;
  MPU_InitStruct.BaseAddress      = 0x30000000;
  MPU_InitStruct.Size             = MPU_REGION_SIZE_128KB;
  MPU_InitStruct.AccessPermission = MPU_REGION_FULL_ACCESS;
  MPU_InitStruct.DisableExec      = MPU_INSTRUCTION_ACCESS_ENABLE;
  MPU_InitStruct.IsCacheable      = MPU_ACCESS_CACHEABLE;
  MPU_InitStruct.IsBufferable     = WBWA;
  HAL_MPU_ConfigRegion(&MPU_InitStruct);

  /* Region 4: 外设寄存器 (0x40000000, 512MB, Non-cache) */
  MPU_InitStruct.Number           = MPU_REGION_NUMBER4;
  MPU_InitStruct.BaseAddress      = 0x40000000;
  MPU_InitStruct.Size             = MPU_REGION_SIZE_512MB;
  MPU_InitStruct.TypeExtField     = MPU_TEX_LEVEL0;
  MPU_InitStruct.AccessPermission = MPU_REGION_FULL_ACCESS;
  MPU_InitStruct.DisableExec      = MPU_INSTRUCTION_ACCESS_DISABLE;
  MPU_InitStruct.IsShareable      = MPU_ACCESS_SHAREABLE;
  MPU_InitStruct.IsCacheable      = NO_CACHE;
  MPU_InitStruct.IsBufferable     = NOT_BUF;
  HAL_MPU_ConfigRegion(&MPU_InitStruct);

  /* Region 5: QSPI (0x90000000, 8MB, WT, 可执行) */
  MPU_InitStruct.Number           = MPU_REGION_NUMBER5;
  MPU_InitStruct.BaseAddress      = 0x90000000;
  MPU_InitStruct.Size             = MPU_REGION_SIZE_8MB;
  MPU_InitStruct.TypeExtField     = MPU_TEX_LEVEL1;
  MPU_InitStruct.AccessPermission = MPU_REGION_PRIV_RO_URO;
  MPU_InitStruct.DisableExec      = MPU_INSTRUCTION_ACCESS_ENABLE;
  MPU_InitStruct.IsShareable      = MPU_ACCESS_NOT_SHAREABLE;
  MPU_InitStruct.IsCacheable      = MPU_ACCESS_CACHEABLE;
  MPU_InitStruct.IsBufferable     = NOT_BUF;
  HAL_MPU_ConfigRegion(&MPU_InitStruct);

  /* 启用 MPU，背景区域非特权无访问权限 */
  HAL_MPU_Enable(MPU_PRIVILEGED_DEFAULT);

  /* 启用 D-Cache 和 I-Cache */
  SCB_EnableDCache();
  SCB_EnableICache();
}

/**
  * @brief  Period elapsed callback in non blocking mode
  * @note   This function is called  when TIM1 interrupt took place, inside
  * HAL_TIM_IRQHandler(). It makes a direct call to HAL_IncTick() to increment
  * a global variable "uwTick" used as application time base.
  * @param  htim : TIM handle
  * @retval None
  */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
  /* USER CODE BEGIN Callback 0 */

  /* USER CODE END Callback 0 */
  if (htim->Instance == TIM1)
  {
    HAL_IncTick();
  }
  /* USER CODE BEGIN Callback 1 */

  /* USER CODE END Callback 1 */
}

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}
#ifdef USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */