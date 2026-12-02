/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.h
  * @brief          : Header for main.c file.
  *                   This file contains the common defines of the application.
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

/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef __MAIN_H
#define __MAIN_H

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include "stm32f4xx_hal.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */

/* USER CODE END Includes */

/* Exported types ------------------------------------------------------------*/
/* USER CODE BEGIN ET */

/* USER CODE END ET */

/* Exported constants --------------------------------------------------------*/
/* USER CODE BEGIN EC */

/* USER CODE END EC */

/* Exported macro ------------------------------------------------------------*/
/* USER CODE BEGIN EM */

/* USER CODE END EM */

/* Exported functions prototypes ---------------------------------------------*/
void Error_Handler(void);

/* USER CODE BEGIN EFP */

/* USER CODE END EFP */

/* Private defines -----------------------------------------------------------*/
#define K_COL0_Pin GPIO_PIN_0
#define K_COL0_GPIO_Port GPIOE
#define K_COL1_Pin GPIO_PIN_1
#define K_COL1_GPIO_Port GPIOE
#define K_COL2_Pin GPIO_PIN_2
#define K_COL2_GPIO_Port GPIOE
#define K_COL3_Pin GPIO_PIN_3
#define K_COL3_GPIO_Port GPIOE
#define K_ROW0_Pin GPIO_PIN_4
#define K_ROW0_GPIO_Port GPIOE
#define K_ROW1_Pin GPIO_PIN_5
#define K_ROW1_GPIO_Port GPIOE
#define K_ROW2_Pin GPIO_PIN_6
#define K_ROW2_GPIO_Port GPIOE
#define LED_PWM_Pin GPIO_PIN_6
#define LED_PWM_GPIO_Port GPIOF

/* USER CODE BEGIN Private defines */

/* USER CODE END Private defines */

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */
