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
#include "stm32g0xx_hal.h"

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
#define PC13_INTERRUPT_Pin GPIO_PIN_13
#define PC13_INTERRUPT_GPIO_Port GPIOC
#define PC13_INTERRUPT_EXTI_IRQn EXTI4_15_IRQn
#define MCU_MOTOR_A_ENCODER_A_Pin GPIO_PIN_0
#define MCU_MOTOR_A_ENCODER_A_GPIO_Port GPIOA
#define PA2_USART2_TX_Pin GPIO_PIN_2
#define PA2_USART2_TX_GPIO_Port GPIOA
#define PA3_USART2_RX_Pin GPIO_PIN_3
#define PA3_USART2_RX_GPIO_Port GPIOA
#define PA5_SW1_EXTI5_Pin GPIO_PIN_5
#define PA5_SW1_EXTI5_GPIO_Port GPIOA
#define PA5_SW1_EXTI5_EXTI_IRQn EXTI4_15_IRQn
#define PA6_SW2_EXTI6_Pin GPIO_PIN_6
#define PA6_SW2_EXTI6_GPIO_Port GPIOA
#define PA6_SW2_EXTI6_EXTI_IRQn EXTI4_15_IRQn
#define PB0_SW3_EXTI10_Pin GPIO_PIN_0
#define PB0_SW3_EXTI10_GPIO_Port GPIOB
#define PB0_SW3_EXTI10_EXTI_IRQn EXTI0_1_IRQn
#define LSM6DSR_INT1_Pin GPIO_PIN_1
#define LSM6DSR_INT1_GPIO_Port GPIOB
#define LSM6DSR_INT1_EXTI_IRQn EXTI0_1_IRQn
#define LSM6DSR_INT2_Pin GPIO_PIN_2
#define LSM6DSR_INT2_GPIO_Port GPIOB
#define LSM6DSR_INT2_EXTI_IRQn EXTI2_3_IRQn
#define PB10_PHASE_A_Pin GPIO_PIN_10
#define PB10_PHASE_A_GPIO_Port GPIOB
#define PB11_PHASE_B_Pin GPIO_PIN_11
#define PB11_PHASE_B_GPIO_Port GPIOB
#define PB13_LED3_Pin GPIO_PIN_13
#define PB13_LED3_GPIO_Port GPIOB
#define PB14_LED2_Pin GPIO_PIN_14
#define PB14_LED2_GPIO_Port GPIOB
#define PB15_LED1_Pin GPIO_PIN_15
#define PB15_LED1_GPIO_Port GPIOB
#define MCU_MOTOR_B_ENCODER_B_Pin GPIO_PIN_6
#define MCU_MOTOR_B_ENCODER_B_GPIO_Port GPIOC
#define PC7_SW4_EXTI7_Pin GPIO_PIN_7
#define PC7_SW4_EXTI7_GPIO_Port GPIOC
#define PC7_SW4_EXTI7_EXTI_IRQn EXTI4_15_IRQn
#define I2C2_SCL_Pin GPIO_PIN_11
#define I2C2_SCL_GPIO_Port GPIOA
#define I2C2_SDA_Pin GPIO_PIN_12
#define I2C2_SDA_GPIO_Port GPIOA
#define PA13_SYS_SWDIO_Pin GPIO_PIN_13
#define PA13_SYS_SWDIO_GPIO_Port GPIOA
#define PA14_SYS_SWCLK_Pin GPIO_PIN_14
#define PA14_SYS_SWCLK_GPIO_Port GPIOA
#define PA15_EN_FAULT_Pin GPIO_PIN_15
#define PA15_EN_FAULT_GPIO_Port GPIOA
#define PD1_PWM_REF_Pin GPIO_PIN_1
#define PD1_PWM_REF_GPIO_Port GPIOD
#define STBY_RESET_Pin GPIO_PIN_2
#define STBY_RESET_GPIO_Port GPIOD
#define MCU_MOTOR_A_ENCODER_B_Pin GPIO_PIN_3
#define MCU_MOTOR_A_ENCODER_B_GPIO_Port GPIOB
#define MCU_MOTOR_B_ENCODER_A_Pin GPIO_PIN_5
#define MCU_MOTOR_B_ENCODER_A_GPIO_Port GPIOB
#define PB7_USART1_RX_Pin GPIO_PIN_7
#define PB7_USART1_RX_GPIO_Port GPIOB

/* USER CODE BEGIN Private defines */

/* USER CODE END Private defines */

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */
