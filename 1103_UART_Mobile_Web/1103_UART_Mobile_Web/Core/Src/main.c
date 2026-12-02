/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : USART clock + DHT11 monitor (STM32F407ZET6)
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "gpio.h"
#include "fsmc.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "lcd.h"
#include <stdio.h>
#include <string.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define RXQ_SIZE        1024
#define DHT_PORT        GPIOC
#define DHT_PIN         GPIO_PIN_13
#define DWT_CYCLES_US   (SystemCoreClock / 1000000U)

/* 按键: PE0=时, PE1=分, PE2=秒, 按下为低电平 */
#define KEY_HOUR_PORT   GPIOE
#define KEY_HOUR_PIN    GPIO_PIN_0
#define KEY_MIN_PORT    GPIOE
#define KEY_MIN_PIN     GPIO_PIN_1
#define KEY_SEC_PORT    GPIOE
#define KEY_SEC_PIN     GPIO_PIN_2
#define KEY_LONG_MS     1000U   /* 长按阈值 */
#define KEY_REPEAT_MS   200U    /* 长按连发间隔 */
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */
uint16_t *SEG_ADDR = (uint16_t *)(0x68000000);
uint8_t smgduan[11] = {0xc0,0xf9,0xa4,0xb0,0x99,0x92,0x82,0xf8,0x80,0x90,0xff};
uint8_t smgwei[6]   = {0xfe,0xfd,0xfb,0xf7,0xef,0xdf};

UART_HandleTypeDef huart1;
TIM_HandleTypeDef htim6;
TIM_HandleTypeDef htim7;

volatile uint8_t  rxq[RXQ_SIZE];
volatile uint16_t rxHead = 0, rxTail = 0;
uint8_t rxByte;

uint8_t  packet[7];
uint8_t  pos = 0;
uint8_t  ack = 0;
uint32_t goodPkt = 0, badPkt = 0;

volatile uint8_t  year2 = 26, month = 11, day = 28, week = 6;
volatile uint8_t  hour = 12, minute = 0, second = 0;

volatile uint8_t  dhtOk = 0;
volatile uint8_t  humiInt = 0, humiDec = 0, tempInt = 0, tempDec = 0;

/* 按键去抖/长按状态 */
typedef struct {
  uint8_t  last;      /* 上次稳定电平, 0=按下(低), 1=松开(高) */
  uint8_t  raw;       /* 当前原始电平 */
  uint8_t  cnt;       /* 去抖计数 */
  uint32_t pressTick; /* 按下时刻(ms) */
  uint8_t  repeated;  /* 长按是否已进入连发 */
} KeyState;
static KeyState keyHour = {1, 1, 0, 0, 0};
static KeyState keyMin  = {1, 1, 0, 0, 0};
static KeyState keySec  = {1, 1, 0, 0, 0};

static const char *WeekName[8] = {"", "Monday", "Tuesday", "Wednesday",
                                  "Thursday", "Friday", "Saturday", "Sunday"};
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */
void MX_USART1_UART_Init(void);
void MX_TIM6_Init(void);
void MX_TIM7_Init(void);
void DWT_Init(void);
void delay_us(uint32_t us);
uint8_t DHT11_Read(void);
void App_Byte(uint8_t b);
void App_Packet(void);
void UART_SendStr(const char *s);
void Send_ENV(void);
void Send_ERR(void);
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
void HAL_UART_MspInit(UART_HandleTypeDef *huart)
{
  GPIO_InitTypeDef g = {0};
  if (huart->Instance == USART1)
  {
    __HAL_RCC_USART1_CLK_ENABLE();
    __HAL_RCC_GPIOA_CLK_ENABLE();
    g.Pin = GPIO_PIN_9 | GPIO_PIN_10;
    g.Mode = GPIO_MODE_AF_PP;
    g.Pull = GPIO_PULLUP;
    g.Speed = GPIO_SPEED_FREQ_HIGH;
    g.Alternate = GPIO_AF7_USART1;
    HAL_GPIO_Init(GPIOA, &g);
    HAL_NVIC_SetPriority(USART1_IRQn, 5, 0);
    HAL_NVIC_EnableIRQ(USART1_IRQn);
  }
}

void HAL_TIM_Base_MspInit(TIM_HandleTypeDef *htim)
{
  if (htim->Instance == TIM6)
  {
    __HAL_RCC_TIM6_CLK_ENABLE();
    HAL_NVIC_SetPriority(TIM6_DAC_IRQn, 6, 0);
    HAL_NVIC_EnableIRQ(TIM6_DAC_IRQn);
  }
  else if (htim->Instance == TIM7)
  {
    __HAL_RCC_TIM7_CLK_ENABLE();
    HAL_NVIC_SetPriority(TIM7_IRQn, 7, 0);
    HAL_NVIC_EnableIRQ(TIM7_IRQn);
  }
}

void MX_USART1_UART_Init(void)
{
  huart1.Instance = USART1;
  huart1.Init.BaudRate = 115200;
  huart1.Init.WordLength = UART_WORDLENGTH_8B;
  huart1.Init.StopBits = UART_STOPBITS_1;
  huart1.Init.Parity = UART_PARITY_NONE;
  huart1.Init.Mode = UART_MODE_TX_RX;
  huart1.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart1.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart1) != HAL_OK)
  {
    Error_Handler();
  }
}

void MX_TIM6_Init(void)
{
  htim6.Instance = TIM6;
  htim6.Init.Prescaler = 8399;
  htim6.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim6.Init.Period = 9999;
  htim6.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  if (HAL_TIM_Base_Init(&htim6) != HAL_OK)
  {
    Error_Handler();
  }
}

void MX_TIM7_Init(void)
{
  htim7.Instance = TIM7;
  htim7.Init.Prescaler = 83;
  htim7.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim7.Init.Period = 999;
  htim7.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  if (HAL_TIM_Base_Init(&htim7) != HAL_OK)
  {
    Error_Handler();
  }
}

void DWT_Init(void)
{
  CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
  DWT->CYCCNT = 0;
  DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
}

void delay_us(uint32_t us)
{
  uint32_t start = DWT->CYCCNT;
  while ((DWT->CYCCNT - start) < us * DWT_CYCLES_US) { }
}

uint8_t DHT11_Read(void)
{
  uint8_t data[5] = {0};
  uint32_t t0, us;
  uint8_t i, chk;

  HAL_GPIO_WritePin(DHT_PORT, DHT_PIN, GPIO_PIN_RESET);
  delay_us(20000);
  HAL_GPIO_WritePin(DHT_PORT, DHT_PIN, GPIO_PIN_SET);
  delay_us(30);

  t0 = DWT->CYCCNT;
  while (HAL_GPIO_ReadPin(DHT_PORT, DHT_PIN) == GPIO_PIN_SET)
    if (DWT->CYCCNT - t0 > 300 * DWT_CYCLES_US) return 0;
  t0 = DWT->CYCCNT;
  while (HAL_GPIO_ReadPin(DHT_PORT, DHT_PIN) == GPIO_PIN_RESET)
    if (DWT->CYCCNT - t0 > 300 * DWT_CYCLES_US) return 0;
  t0 = DWT->CYCCNT;
  while (HAL_GPIO_ReadPin(DHT_PORT, DHT_PIN) == GPIO_PIN_SET)
    if (DWT->CYCCNT - t0 > 300 * DWT_CYCLES_US) return 0;

  for (i = 0; i < 40; i++)
  {
    t0 = DWT->CYCCNT;
    while (HAL_GPIO_ReadPin(DHT_PORT, DHT_PIN) == GPIO_PIN_RESET)
      if (DWT->CYCCNT - t0 > 200 * DWT_CYCLES_US) return 0;
    t0 = DWT->CYCCNT;
    while (HAL_GPIO_ReadPin(DHT_PORT, DHT_PIN) == GPIO_PIN_SET)
      if (DWT->CYCCNT - t0 > 200 * DWT_CYCLES_US) return 0;
    us = (DWT->CYCCNT - t0) / DWT_CYCLES_US;
    data[i / 8] <<= 1;
    if (us > 40) data[i / 8] |= 1;
  }

  chk = (uint8_t)(data[0] + data[1] + data[2] + data[3]);
  if (chk != data[4]) return 0;

  humiInt = data[0];
  humiDec = data[1];
  tempInt = data[2] & 0x7F;
  tempDec = data[3];
  return 1;
}

/* 串口发送字符串 */
void UART_SendStr(const char *s)
{
  HAL_UART_Transmit(&huart1, (uint8_t *)s, strlen(s), 100);
}

/* 7字节校时包: 校验合法性, 成功则更新时间并回 TIME,OK, 失败回 TIME,FAIL */
void App_Packet(void)
{
  uint8_t y = packet[0], m = packet[1], d = packet[2], w = packet[3];
  uint8_t hh = packet[4], mm = packet[5], ss = packet[6];
  const uint8_t mdays[13] = {0,31,28,31,30,31,30,31,31,30,31,30,31};
  uint8_t md = mdays[m];
  char rsp[64];

  if (m == 2 && ((y % 4) == 0)) md = 29;

  if (m >= 1 && m <= 12 && d >= 1 && d <= md && w >= 1 && w <= 7 &&
      hh < 24 && mm < 60 && ss < 60)
  {
    year2 = y; month = m; day = d; week = w;
    hour = hh; minute = mm; second = ss;
    goodPkt++;
    sprintf(rsp, "TIME,OK,20%02u-%02u-%02u %02u:%02u:%02u\r\n",
            y, m, d, hh, mm, ss);
  }
  else
  {
    badPkt++;
    sprintf(rsp, "TIME,FAIL,20%02u-%02u-%02u %02u:%02u:%02u\r\n",
            y, m, d, hh, mm, ss);
  }
  UART_SendStr(rsp);
}

/* 每收到一个下行字节回文本 ACK(替代旧版二进制单字节 ACK); 0xFF 用于重同步 */
void App_Byte(uint8_t b)
{
  char ackstr[16];

  if (b == 0xFF)
  {
    pos = 0;                       /* 探测字节: 清空组包边界, 重新等待7字节 */
    UART_SendStr("ACK,SYNC\r\n");
    return;
  }

  packet[pos++] = b;
  ack++;
  sprintf(ackstr, "ACK,%u\r\n", ack);
  UART_SendStr(ackstr);

  if (pos >= 7)
  {
    pos = 0;
    App_Packet();
  }
}

/* 上报有效环境样本 */
void Send_ENV(void)
{
  char s[80];
  sprintf(s, "ENV,20%02u-%02u-%02u %02u:%02u:%02u,%u.%u,%u.%u,OK\r\n",
          year2, month, day, hour, minute, second,
          tempInt, tempDec, humiInt, humiDec);
  UART_SendStr(s);
}

/* 上报传感器错误(保留旧值, 由上位机决定保留显示) */
void Send_ERR(void)
{
  char s[48];
  sprintf(s, "ERR,20%02u-%02u-%02u %02u:%02u:%02u,DHT11\r\n",
          year2, month, day, hour, minute, second);
  UART_SendStr(s);
}

/* 单个按键处理: 短按+1, 长按连续快调; field 指向 hour/minute/second, mod 为进制 */
static void KEY_Process(KeyState *ks, GPIO_TypeDef *port, uint16_t pin,
                        volatile uint8_t *field, uint8_t mod, uint32_t now)
{
  uint8_t raw = (HAL_GPIO_ReadPin(port, pin) == GPIO_PIN_RESET) ? 0U : 1U;

  if (raw != ks->raw)            /* 电平变化, 重新开始去抖 */
  {
    ks->raw = raw;
    ks->cnt = 0;
  }
  else if (ks->cnt < 100)
  {
    ks->cnt++;
  }

  /* 约 20ms 稳定后才确认新电平 (主循环约 5ms 调用一次) */
  if (ks->cnt >= 4 && ks->last != ks->raw)
  {
    ks->last = ks->raw;
    if (ks->last == 0U)          /* 确认按下 */
    {
      ks->pressTick = now;
      ks->repeated = 0;
      *field = (*field + 1U) % mod;   /* 短按立即 +1 */
    }
  }

  /* 长按连发 */
  if (ks->last == 0U)
  {
    if (!ks->repeated && (now - ks->pressTick) >= KEY_LONG_MS)
    {
      ks->repeated = 1;
      ks->pressTick = now;
    }
    if (ks->repeated && (now - ks->pressTick) >= KEY_REPEAT_MS)
    {
      ks->pressTick = now;
      *field = (*field + 1U) % mod;
    }
  }
}

/* 扫描三个按键 */
static void KEY_Scan(uint32_t now)
{
  KEY_Process(&keyHour, KEY_HOUR_PORT, KEY_HOUR_PIN, &hour,   24U, now);
  KEY_Process(&keyMin,  KEY_MIN_PORT,  KEY_MIN_PIN,  &minute, 60U, now);
  KEY_Process(&keySec,  KEY_SEC_PORT,  KEY_SEC_PIN,  &second, 60U, now);
}
/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{
  /* USER CODE BEGIN 1 */
  char buf[40];
  /* USER CODE END 1 */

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
  MX_FSMC_Init();
  /* USER CODE BEGIN 2 */
  /* PE0/PE1/PE2 = 时/分/秒调时按键, 上拉输入, 按下接地为低电平 */
  GPIO_InitTypeDef key = {0};
  key.Pin  = GPIO_PIN_0 | GPIO_PIN_1 | GPIO_PIN_2;
  key.Mode = GPIO_MODE_INPUT;
  key.Pull = GPIO_PULLUP;
  key.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOE, &key);

  MX_USART1_UART_Init();
  MX_TIM6_Init();
  MX_TIM7_Init();
  DWT_Init();

  GPIO_InitTypeDef gd = {0};
  HAL_GPIO_WritePin(DHT_PORT, DHT_PIN, GPIO_PIN_SET);
  gd.Pin = DHT_PIN;
  gd.Mode = GPIO_MODE_OUTPUT_OD;
  gd.Pull = GPIO_PULLUP;
  gd.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(DHT_PORT, &gd);

  HAL_TIM_Base_Start_IT(&htim6);
  HAL_TIM_Base_Start_IT(&htim7);
  HAL_UART_Receive_IT(&huart1, &rxByte, 1);

  LCD_Init();
  LCD_Clear(WHITE);
  LCD_PrintCenter(0, 24, (u8 *)"USART Clock + DHT11 Monitor", BLACK, WHITE, 16, 0);
  LCD_Fill(80, 64, 207, 95, GREEN);
  LCD_ShowString(80, 64, (u8 *)"12:00:00", BLACK, GREEN, 32, 0);
  LCD_PrintCenter(0, 100, (u8 *)"2026-11-28   Saturday", BLACK, WHITE, 16, 0);
  LCD_Fill(0, 116, 320, 240, BLUE);
  LCD_ShowString(8, 120, (u8 *)"Temp: --.- C", WHITE, BLUE, 24, 0);
  LCD_ShowString(8, 144, (u8 *)"Humi: --.- %RH", WHITE, BLUE, 24, 0);
  LCD_ShowString(8, 208, (u8 *)"DHT11: --", WHITE, BLUE, 16, 0);
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  uint32_t lcdTick = HAL_GetTick();
  uint32_t dhtTick = HAL_GetTick();
  while (1)
  {
    KEY_Scan(HAL_GetTick());   /* 扫描 PE0/1/2 调时按键 */

    while (rxTail != rxHead)
    {
      uint8_t b = rxq[rxTail++];
      if (rxTail >= RXQ_SIZE) rxTail = 0;
      App_Byte(b);
    }

    if (HAL_GetTick() - lcdTick >= 200)
    {
      lcdTick = HAL_GetTick();
      sprintf(buf, "%02u:%02u:%02u", hour, minute, second);
      LCD_ShowString(80, 64, (u8 *)buf, BLACK, GREEN, 32, 0);
      sprintf(buf, "20%02u-%02u-%02u   %s", year2, month, day, WeekName[week]);
      LCD_PrintCenter(0, 100, (u8 *)buf, BLACK, WHITE, 16, 0);
    }

    if (HAL_GetTick() - dhtTick >= 2000)
    {
      dhtTick = HAL_GetTick();
      if (HAL_GetTick() > 2000)
      {
        dhtOk = DHT11_Read();
        LCD_Fill(0, 120, 320, 168, BLUE);
        if (dhtOk)
        {
          sprintf(buf, "Temp: %2u.%u C", tempInt, tempDec);
          LCD_ShowString(8, 120, (u8 *)buf, WHITE, BLUE, 24, 0);
          sprintf(buf, "Humi: %2u.%u %%RH", humiInt, humiDec);
          LCD_ShowString(8, 144, (u8 *)buf, WHITE, BLUE, 24, 0);
        }
        else
        {
          LCD_ShowString(8, 120, (u8 *)"Temp: --.- C", WHITE, BLUE, 24, 0);
          LCD_ShowString(8, 144, (u8 *)"Humi: --.- %RH", WHITE, BLUE, 24, 0);
        }
        sprintf(buf, "DHT11: %s", dhtOk ? "OK" : "ERR");
        LCD_Fill(0, 208, 320, 224, BLUE);
        LCD_ShowString(8, 208, (u8 *)buf, WHITE, BLUE, 16, 0);

        /* 经 USART1 上报: 有效样本 ENV, 失败 ERR(上位机保留旧值) */
        if (dhtOk) Send_ENV(); else Send_ERR();
      }
    }
    HAL_Delay(5);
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

  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = 4;
  RCC_OscInitStruct.PLL.PLLN = 168;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = 4;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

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
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
  if (huart->Instance == USART1)
  {
    uint16_t next = (uint16_t)((rxHead + 1) % RXQ_SIZE);
    if (next != rxTail)
    {
      rxq[rxHead] = rxByte;
      rxHead = next;
    }
    HAL_UART_Receive_IT(&huart1, &rxByte, 1);
  }
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
  if (huart->Instance == USART1)
  {
    HAL_UART_Receive_IT(&huart1, &rxByte, 1);
  }
}

void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
  if (htim->Instance == TIM6)
  {
    second++;
    if (second >= 60) { second = 0; minute++; }
    if (minute >= 60) { minute = 0; hour++; }
    if (hour >= 24)   { hour = 0; }
  }
  else if (htim->Instance == TIM7)
  {
    static uint8_t idx = 0;
    uint8_t d;
    uint8_t dp = 0xFF;
    switch (idx)
    {
      case 0: d = hour / 10;   break;
      case 1: d = hour % 10;   dp = 0x7F; break;
      case 2: d = minute / 10; break;
      case 3: d = minute % 10; dp = 0x7F; break;
      case 4: d = second / 10; break;
      default: d = second % 10; break;
    }
    *SEG_ADDR = (uint16_t)((smgwei[idx] << 8) | (smgduan[d] & dp));
    idx = (uint8_t)((idx + 1) % 6);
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
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}

#ifdef  USE_FULL_ASSERT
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
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
