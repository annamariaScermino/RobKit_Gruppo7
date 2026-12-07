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
#include "stm32h7xx_hal.h"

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
#define PE2_MIC_SAI1_CLK_Pin GPIO_PIN_2
#define PE2_MIC_SAI1_CLK_GPIO_Port GPIOE
#define PE3_GPIO40_IO36_Pin GPIO_PIN_3
#define PE3_GPIO40_IO36_GPIO_Port GPIOE
#define PC14_RCC_OSC32_IN_Pin GPIO_PIN_14
#define PC14_RCC_OSC32_IN_GPIO_Port GPIOC
#define PC15_RCC_OSC32_OUT_Pin GPIO_PIN_15
#define PC15_RCC_OSC32_OUT_GPIO_Port GPIOC
#define PF0_GPIO40_I2C5_SDA_Pin GPIO_PIN_0
#define PF0_GPIO40_I2C5_SDA_GPIO_Port GPIOF
#define PF1_GPIO40_I2C5_SCL_Pin GPIO_PIN_1
#define PF1_GPIO40_I2C5_SCL_GPIO_Port GPIOF
#define PF4_OCTO_P2_CLK_Pin GPIO_PIN_4
#define PF4_OCTO_P2_CLK_GPIO_Port GPIOF
#define PF6_OCTO_P1_IO3_Pin GPIO_PIN_6
#define PF6_OCTO_P1_IO3_GPIO_Port GPIOF
#define PF7_OCTO_P1_IO2_Pin GPIO_PIN_7
#define PF7_OCTO_P1_IO2_GPIO_Port GPIOF
#define PF8_OCTO_P1_IO0_Pin GPIO_PIN_8
#define PF8_OCTO_P1_IO0_GPIO_Port GPIOF
#define PF9_OCTO_P1_IO1_Pin GPIO_PIN_9
#define PF9_OCTO_P1_IO1_GPIO_Port GPIOF
#define PF10_OCTO_P1_CLK_Pin GPIO_PIN_10
#define PF10_OCTO_P1_CLK_GPIO_Port GPIOF
#define PH0_RCC_OSC_IN_Pin GPIO_PIN_0
#define PH0_RCC_OSC_IN_GPIO_Port GPIOH
#define PH1_RCC_OSC_OUT_Pin GPIO_PIN_1
#define PH1_RCC_OSC_OUT_GPIO_Port GPIOH
#define PC1_BNRG_SPI2_MOSI_Pin GPIO_PIN_1
#define PC1_BNRG_SPI2_MOSI_GPIO_Port GPIOC
#define PC2_C_BNRG_SPI2_MISO_Pin GPIO_PIN_2
#define PC2_C_BNRG_SPI2_MISO_GPIO_Port GPIOC
#define PA0_MTR_BRD_UART4_TXD_Pin GPIO_PIN_0
#define PA0_MTR_BRD_UART4_TXD_GPIO_Port GPIOA
#define PA1_MTR_BRD_UART4_RXD_Pin GPIO_PIN_1
#define PA1_MTR_BRD_UART4_RXD_GPIO_Port GPIOA
#define PA5_GPIO40_PWM0_IO32_Pin GPIO_PIN_5
#define PA5_GPIO40_PWM0_IO32_GPIO_Port GPIOA
#define PA7_GPIO40_IO11_Pin GPIO_PIN_7
#define PA7_GPIO40_IO11_GPIO_Port GPIOA
#define PC4_GPIO40_IO13_Pin GPIO_PIN_4
#define PC4_GPIO40_IO13_GPIO_Port GPIOC
#define PB0_GPIO40_IO38_Pin GPIO_PIN_0
#define PB0_GPIO40_IO38_GPIO_Port GPIOB
#define PB1_GPIO40_IO15_Pin GPIO_PIN_1
#define PB1_GPIO40_IO15_GPIO_Port GPIOB
#define PB2_OCTO_P1_DQS_Pin GPIO_PIN_2
#define PB2_OCTO_P1_DQS_GPIO_Port GPIOB
#define PF11_GPIO40_IO29_Pin GPIO_PIN_11
#define PF11_GPIO40_IO29_GPIO_Port GPIOF
#define PF12_BUZZER_PWM_Pin GPIO_PIN_12
#define PF12_BUZZER_PWM_GPIO_Port GPIOF
#define PG0_OCTO_P2_IO4_Pin GPIO_PIN_0
#define PG0_OCTO_P2_IO4_GPIO_Port GPIOG
#define PG1_OCTO_P2_IO5_Pin GPIO_PIN_1
#define PG1_OCTO_P2_IO5_GPIO_Port GPIOG
#define PE7_GPIO40_IO31_Pin GPIO_PIN_7
#define PE7_GPIO40_IO31_GPIO_Port GPIOE
#define PE8_GPIO40_IO37_Pin GPIO_PIN_8
#define PE8_GPIO40_IO37_GPIO_Port GPIOE
#define PE9_OCTO_P1_IO6_Pin GPIO_PIN_9
#define PE9_OCTO_P1_IO6_GPIO_Port GPIOE
#define PE10_GPIO40_IO16_Pin GPIO_PIN_10
#define PE10_GPIO40_IO16_GPIO_Port GPIOE
#define PE11_GPIO40_IO18_Pin GPIO_PIN_11
#define PE11_GPIO40_IO18_GPIO_Port GPIOE
#define PE12_BNRG_GPIO_IRQ_Pin GPIO_PIN_12
#define PE12_BNRG_GPIO_IRQ_GPIO_Port GPIOE
#define PE12_BNRG_GPIO_IRQ_EXTI_IRQn EXTI15_10_IRQn
#define PE13_GPIO40_IO40_Pin GPIO_PIN_13
#define PE13_GPIO40_IO40_GPIO_Port GPIOE
#define PE15_MTR_BRD_GPIO_RST_Pin GPIO_PIN_15
#define PE15_MTR_BRD_GPIO_RST_GPIO_Port GPIOE
#define PB10_GPIO40_I2C2_SCL_Pin GPIO_PIN_10
#define PB10_GPIO40_I2C2_SCL_GPIO_Port GPIOB
#define PB11_GPIO40_I2C2_SDA_Pin GPIO_PIN_11
#define PB11_GPIO40_I2C2_SDA_GPIO_Port GPIOB
#define PB12_BNRG_SPI2_NSS_Pin GPIO_PIN_12
#define PB12_BNRG_SPI2_NSS_GPIO_Port GPIOB
#define PB13_GPIO40_UART5_TX_Pin GPIO_PIN_13
#define PB13_GPIO40_UART5_TX_GPIO_Port GPIOB
#define CAN_INT_Pin GPIO_PIN_14
#define CAN_INT_GPIO_Port GPIOB
#define CAN_INT_EXTI_IRQn EXTI15_10_IRQn
#define PB15_GPIO40_IO26_Pin GPIO_PIN_15
#define PB15_GPIO40_IO26_GPIO_Port GPIOB
#define PD8_VCP_USART3_TX_Pin GPIO_PIN_8
#define PD8_VCP_USART3_TX_GPIO_Port GPIOD
#define PD9_VCP_USART3_RX_Pin GPIO_PIN_9
#define PD9_VCP_USART3_RX_GPIO_Port GPIOD
#define CAN_CS_Pin GPIO_PIN_10
#define CAN_CS_GPIO_Port GPIOD
#define PD11_BNRG_GPIO_RST_Pin GPIO_PIN_11
#define PD11_BNRG_GPIO_RST_GPIO_Port GPIOD
#define PD14_GPIO40_IO35_Pin GPIO_PIN_14
#define PD14_GPIO40_IO35_GPIO_Port GPIOD
#define PD15_GPIO40_IO12_Pin GPIO_PIN_15
#define PD15_GPIO40_IO12_GPIO_Port GPIOD
#define PK1_GPIO40_GPCLK_IO7_Pin GPIO_PIN_1
#define PK1_GPIO40_GPCLK_IO7_GPIO_Port GPIOK
#define PG3_OCTO_P1_RST_Pin GPIO_PIN_3
#define PG3_OCTO_P1_RST_GPIO_Port GPIOG
#define PG4_SW5_Pin GPIO_PIN_4
#define PG4_SW5_GPIO_Port GPIOG
#define PG4_SW5_EXTI_IRQn EXTI4_IRQn
#define PG5_SW4_Pin GPIO_PIN_5
#define PG5_SW4_GPIO_Port GPIOG
#define PG5_SW4_EXTI_IRQn EXTI9_5_IRQn
#define PG6_OCTO_P1_CE_Pin GPIO_PIN_6
#define PG6_OCTO_P1_CE_GPIO_Port GPIOG
#define PG7_SW3_Pin GPIO_PIN_7
#define PG7_SW3_GPIO_Port GPIOG
#define PG7_SW3_EXTI_IRQn EXTI9_5_IRQn
#define PG8_LED3_YELLOW_Pin GPIO_PIN_8
#define PG8_LED3_YELLOW_GPIO_Port GPIOG
#define PC6_GPIO40_PWM1_IO33_Pin GPIO_PIN_6
#define PC6_GPIO40_PWM1_IO33_GPIO_Port GPIOC
#define PC7_LED2_GREEN_Pin GPIO_PIN_7
#define PC7_LED2_GREEN_GPIO_Port GPIOC
#define PC8_LED1_RED_Pin GPIO_PIN_8
#define PC8_LED1_RED_GPIO_Port GPIOC
#define PC9_MTR_BRD_I2C3_SDA_Pin GPIO_PIN_9
#define PC9_MTR_BRD_I2C3_SDA_GPIO_Port GPIOC
#define PA8_MTR_BRD_I2C3_SCL_Pin GPIO_PIN_8
#define PA8_MTR_BRD_I2C3_SCL_GPIO_Port GPIOA
#define PA12_BNRG_SPI2_CLK_Pin GPIO_PIN_12
#define PA12_BNRG_SPI2_CLK_GPIO_Port GPIOA
#define PA13_SWD_SWDIO_Pin GPIO_PIN_13
#define PA13_SWD_SWDIO_GPIO_Port GPIOA
#define PA14_SWD_SWCLK_Pin GPIO_PIN_14
#define PA14_SWD_SWCLK_GPIO_Port GPIOA
#define PA15_IMG_TOF_SPI3_NSS_Pin GPIO_PIN_15
#define PA15_IMG_TOF_SPI3_NSS_GPIO_Port GPIOA
#define PD1_IMU_GPIO_CS_Pin GPIO_PIN_1
#define PD1_IMU_GPIO_CS_GPIO_Port GPIOD
#define PD2_GPIO40_UART5_RX_Pin GPIO_PIN_2
#define PD2_GPIO40_UART5_RX_GPIO_Port GPIOD
#define PD4_OCTO_P1_IO4_Pin GPIO_PIN_4
#define PD4_OCTO_P1_IO4_GPIO_Port GPIOD
#define PD5_OCTO_P1_IO5_Pin GPIO_PIN_5
#define PD5_OCTO_P1_IO5_GPIO_Port GPIOD
#define PD6_MIC_SAI1_DOUT_Pin GPIO_PIN_6
#define PD6_MIC_SAI1_DOUT_GPIO_Port GPIOD
#define PD7_OCTO_P1_IO7_Pin GPIO_PIN_7
#define PD7_OCTO_P1_IO7_GPIO_Port GPIOD
#define PG10_OCTO_P2_IO6_Pin GPIO_PIN_10
#define PG10_OCTO_P2_IO6_GPIO_Port GPIOG
#define PG11_OCTO_P2_IO7_Pin GPIO_PIN_11
#define PG11_OCTO_P2_IO7_GPIO_Port GPIOG
#define PG12_PCTO_P2_NCS_Pin GPIO_PIN_12
#define PG12_PCTO_P2_NCS_GPIO_Port GPIOG
#define PB4_MAG_GPIO_CS_Pin GPIO_PIN_4
#define PB4_MAG_GPIO_CS_GPIO_Port GPIOB
#define PB6_SHRD_I2C1_SCL_Pin GPIO_PIN_6
#define PB6_SHRD_I2C1_SCL_GPIO_Port GPIOB
#define PB7_SHRD_I2C1_SDA_Pin GPIO_PIN_7
#define PB7_SHRD_I2C1_SDA_GPIO_Port GPIOB
#define PB9_IMG_BRD_GPIO_PWR_EN_Pin GPIO_PIN_9
#define PB9_IMG_BRD_GPIO_PWR_EN_GPIO_Port GPIOB

/* USER CODE BEGIN Private defines */

/* USER CODE END Private defines */

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */
