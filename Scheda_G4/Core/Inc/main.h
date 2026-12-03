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
#include "stm32g4xx_hal.h"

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
#define Trig3_Pin GPIO_PIN_14
#define Trig3_GPIO_Port GPIOC
#define ledYellow1_Pin GPIO_PIN_1
#define ledYellow1_GPIO_Port GPIOC
#define ledRed_Pin GPIO_PIN_2
#define ledRed_GPIO_Port GPIOC
#define ledYellow2_Pin GPIO_PIN_3
#define ledYellow2_GPIO_Port GPIOC
#define VRx_Sx_Pin GPIO_PIN_0
#define VRx_Sx_GPIO_Port GPIOA
#define VRy_Sx_Pin GPIO_PIN_1
#define VRy_Sx_GPIO_Port GPIOA
#define echo2_Pin GPIO_PIN_4
#define echo2_GPIO_Port GPIOA
#define ledGreen_Pin GPIO_PIN_5
#define ledGreen_GPIO_Port GPIOA
#define VRx_Dx_Pin GPIO_PIN_6
#define VRx_Dx_GPIO_Port GPIOA
#define VRy_Dx_Pin GPIO_PIN_7
#define VRy_Dx_GPIO_Port GPIOA
#define button2_Pin GPIO_PIN_5
#define button2_GPIO_Port GPIOC
#define button2_EXTI_IRQn EXTI9_5_IRQn
#define echo4_Pin GPIO_PIN_1
#define echo4_GPIO_Port GPIOB
#define button1_Pin GPIO_PIN_6
#define button1_GPIO_Port GPIOC
#define button1_EXTI_IRQn EXTI9_5_IRQn
#define button3_Pin GPIO_PIN_7
#define button3_GPIO_Port GPIOC
#define button3_EXTI_IRQn EXTI9_5_IRQn
#define echo3_Pin GPIO_PIN_8
#define echo3_GPIO_Port GPIOC
#define Trig4_Pin GPIO_PIN_9
#define Trig4_GPIO_Port GPIOC
#define Trig2_Pin GPIO_PIN_14
#define Trig2_GPIO_Port GPIOA
#define Trig1_Pin GPIO_PIN_11
#define Trig1_GPIO_Port GPIOC
#define echo1_Pin GPIO_PIN_4
#define echo1_GPIO_Port GPIOB

/* USER CODE BEGIN Private defines */

/* USER CODE END Private defines */

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */
