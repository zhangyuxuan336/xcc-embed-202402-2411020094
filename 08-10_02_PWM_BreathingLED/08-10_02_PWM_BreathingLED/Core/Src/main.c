/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : 实验 08-10：按键控制 LED 灯效（常亮 / 闪烁 / 呼吸）
  *                  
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
#include "tim.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
typedef enum
{
  MODE_ON     = 0,   /* 常亮:  CCR1 保持 800 (100%) */
  MODE_BLINK  = 1,   /* 闪烁:  每 500ms 在 0/800 间翻转, 完整周期约 1s */
  MODE_BREATH = 2,   /* 呼吸:  CCR1 在 0~800 之间渐变 */
  MODE_COUNT
} LedMode_t;
/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
/* ---- 呼吸速度: 0=基础2s, 1=改速4s (只改更新间隔, 不改 TIM6 节拍) ---- */
#define BREATH_4S_ENABLE   0
#if BREATH_4S_ENABLE
  #define BREATH_UPDATE_MS  10U
  #define BREATH_STEP       4U
#else
  #define BREATH_UPDATE_MS  5U
  #define BREATH_STEP       4U
#endif

/* ---- 任务1 固定占空比测试: 置 1 时禁用灯效逻辑, 只输出 TEST_CCR ---- */
#define FIXED_DUTY_TEST    0
#define TEST_CCR           400U

#define PWM_CCR_MAX       800U              /* ARR=799, 800 即近似 100% 占空比 */
#define BLINK_HALF_MS     500U              /* 闪烁半周期 */

/* 矩阵键盘扫描: 每 5ms 扫一次, 连续 3 次(约 15ms)确认一次按下 */
#define KEY_SCAN_MS        5U
#define KEY_STABLE_CNT     3U
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */
/* TIM6 每 1ms +1 (中断中递增, 主循环读取) */
static volatile uint32_t g_ms_tick = 0;

/* 应用状态(仅主循环访问) */
static LedMode_t  g_mode       = MODE_ON;   /* 上电默认常亮 */
static uint16_t   g_ccr        = PWM_CCR_MAX;
static int8_t     g_breath_dir = +1;         /* +1 变亮, -1 变暗 */
static uint32_t   g_act_ms     = 0;

/* 矩阵按键状态(仅主循环访问) */
static uint8_t    g_key_last   = 0;   /* 上一次扫描到的键值(0=无按键) */
static uint8_t    g_key_stable = 0;   /* 连续相同键值计数(消抖) */
static uint8_t    g_key_lock   = 0;   /* 按下锁: 1=已按下, 松开后才允许再次切换 */
static uint32_t   g_key_scan_ms= 0;   /* 上次扫描时刻 */
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */
static uint32_t APP_GetTick(void);
static void     APP_SetMode(LedMode_t mode);
static uint8_t  KEY_MatrixScan(void);
static void     KEY_Process(uint32_t now);
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
static uint32_t APP_GetTick(void)
{
  return g_ms_tick;
}

/**
  * @brief  扫描 3x4 矩阵键盘, 返回键值 1~12, 无按键返回 0
  * @note   行 PE4~PE6 逐行拉低, 列 PE0~PE3 上拉输入读回。
  *         键值 = 行号(0~2)*4 + 列号(1~4), 与 0602-MatrixKey 实验一致。
  */
static uint8_t KEY_MatrixScan(void)
{
  uint8_t row, val, key = 0;
  volatile uint32_t d;

  for (row = 0; row < 3; row++)
  {
    /* 仅当前行输出低电平, 其余行保持高电平 */
    GPIOE->ODR = (uint16_t)~(1U << (row + 4));
    for (d = 0; d < 300U; d++) { }            /* 简短延时, 等待电平稳定 */
    val = (uint8_t)(GPIOE->IDR & 0x0F);       /* 读低 4 位 = PE0~PE3 列 */

    if (val != 0x0F)                          /* 有列被拉低 => 有键按下 */
    {
      uint8_t col;
      switch (val)
      {
        case 0x0E: col = 1; break;            /* PE0 列 */
        case 0x0D: col = 2; break;            /* PE1 列 */
        case 0x0B: col = 3; break;            /* PE2 列 */
        case 0x07: col = 4; break;            /* PE3 列 */
        default  : col = 0; break;
      }
      if (col) key = (uint8_t)(row * 4U + col);
      break;
    }
  }

  GPIOE->ODR |= 0x70U;                        /* 恢复 PE4~PE6 全部输出高 */
  return key;
}

/**
  * @brief  矩阵按键处理: 消抖 + 按住只切换一次
  */
static void KEY_Process(uint32_t now)
{
  uint8_t k;

  if ((int32_t)(now - g_key_scan_ms) < (int32_t)KEY_SCAN_MS)
  {
    return;                                   /* 未到扫描周期 */
  }
  g_key_scan_ms += KEY_SCAN_MS;

  k = KEY_MatrixScan();

  if (k == g_key_last)
  {
    if (g_key_stable < KEY_STABLE_CNT) g_key_stable++;
  }
  else
  {
    g_key_last   = k;
    g_key_stable = 0;
  }

  if (k == 0)
  {
    g_key_lock = 0;                           /* 已松开, 允许下一次按下 */
  }
  else if ((!g_key_lock) && (g_key_stable >= KEY_STABLE_CNT))
  {
    g_key_lock = 1;                           /* 锁住, 按住期间不再切换 */
    APP_SetMode((LedMode_t)((g_mode + 1) % MODE_COUNT));  /* 任意键循环切换模式 */
  }
}

/* 切换模式: 合理重置亮度/方向/计时基准, 使效果稳定可重复 */
static void APP_SetMode(LedMode_t mode)
{
  g_mode   = mode;
  g_act_ms = APP_GetTick();

  switch (mode)
  {
    case MODE_ON:
      g_ccr = PWM_CCR_MAX;
      break;
    case MODE_BLINK:
      g_ccr = PWM_CCR_MAX;      /* 从亮开始, 每 500ms 翻转 */
      break;
    case MODE_BREATH:
      g_ccr        = 0;         /* 从熄灭开始渐变变亮 */
      g_breath_dir = +1;
      break;
    default:
      break;
  }
  __HAL_TIM_SET_COMPARE(&htim10, TIM_CHANNEL_1, g_ccr);
}
/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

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
  MX_TIM6_Init();
  MX_TIM10_Init();
  /* USER CODE BEGIN 2 */
  /* TIM6: 启动 1ms 更新中断 (HAL 时基仍为 SysTick, 两者不冲突) */
  HAL_TIM_Base_Start_IT(&htim6);

  /* TIM10_CH1: 启动 PWM 输出 */
  HAL_TIM_PWM_Start(&htim10, TIM_CHANNEL_1);

  /* 上电默认常亮: CCR1 = 800 */
  g_mode   = MODE_ON;
  g_ccr    = PWM_CCR_MAX;
  __HAL_TIM_SET_COMPARE(&htim10, TIM_CHANNEL_1, g_ccr);
  g_act_ms = APP_GetTick();
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    /* 非阻塞: 按键消抖 + 三模式灯效更新, 保证按键始终可响应 */
#if FIXED_DUTY_TEST
    /* 任务1 固定占空比测试: 灯效逻辑停用, CCR1 保持 TEST_CCR */
    __HAL_TIM_SET_COMPARE(&htim10, TIM_CHANNEL_1, (uint16_t)TEST_CCR);
#else
    uint32_t now = APP_GetTick();

    /* ---------- 1) 矩阵键盘扫描 + 消抖 (任意键循环切换模式) ---------- */
    KEY_Process(now);

    /* ---------- 2) 灯效更新 (非阻塞) ---------- */
    switch (g_mode)
    {
      case MODE_ON:
        /* 常亮: CCR1 保持 800, 无需周期更新 */
        break;

      case MODE_BLINK:
        /* 闪烁: 每 500ms 翻转一次, 完整周期约 1s */
        if ((int32_t)(now - g_act_ms) >= (int32_t)BLINK_HALF_MS)
        {
          g_act_ms += BLINK_HALF_MS;
          g_ccr = (g_ccr == PWM_CCR_MAX) ? 0U : PWM_CCR_MAX;
          __HAL_TIM_SET_COMPARE(&htim10, TIM_CHANNEL_1, g_ccr);
        }
        break;

      case MODE_BREATH:
        /* 呼吸: 每 BREATH_UPDATE_MS 更新一次, 步长 BREATH_STEP, 范围 0-800 */
        if ((int32_t)(now - g_act_ms) >= (int32_t)BREATH_UPDATE_MS)
        {
          g_act_ms += BREATH_UPDATE_MS;

          if (g_breath_dir > 0)
          {
            g_ccr += BREATH_STEP;
            if (g_ccr >= PWM_CCR_MAX) { g_ccr = PWM_CCR_MAX; g_breath_dir = -1; }
          }
          else
          {
            g_ccr = (g_ccr >= BREATH_STEP) ? (uint16_t)(g_ccr - BREATH_STEP) : 0U;
            if (g_ccr == 0) { g_breath_dir = +1; }
          }
          __HAL_TIM_SET_COMPARE(&htim10, TIM_CHANNEL_1, g_ccr);
        }
        break;

      default:
        break;
    }
#endif /* !FIXED_DUTY_TEST */
    /* USER CODE END 3 */
  }
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Configure the main internal regulator output voltage
  */
  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = 8;
  RCC_OscInitStruct.PLL.PLLN = 336;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = 4;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV4;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV2;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_5) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */
/* TIM6 更新中断: 只递增 1ms 计数 (HAL 时基仍为 SysTick) */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
  if (htim->Instance == TIM6)
  {
    g_ms_tick++;
  }
}
/* USER CODE END 4 */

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
  * @param  line: assert_param error line number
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
