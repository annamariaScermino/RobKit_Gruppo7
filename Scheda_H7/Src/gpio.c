/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    gpio.c
  * @brief   This file provides code for the configuration
  *          of all used GPIO pins.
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
#include "gpio.h"

/* USER CODE BEGIN 0 */

/* USER CODE END 0 */

/*----------------------------------------------------------------------------*/
/* Configure GPIO                                                             */
/*----------------------------------------------------------------------------*/
/* USER CODE BEGIN 1 */

/* USER CODE END 1 */

/** Configure pins as
        * Analog
        * Input
        * Output
        * EVENT_OUT
        * EXTI
*/
void MX_GPIO_Init(void)
{

  GPIO_InitTypeDef GPIO_InitStruct = {0};

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOE_CLK_ENABLE();
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOF_CLK_ENABLE();
  __HAL_RCC_GPIOH_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();
  __HAL_RCC_GPIOG_CLK_ENABLE();
  __HAL_RCC_GPIOD_CLK_ENABLE();
  __HAL_RCC_GPIOJ_CLK_ENABLE();
  __HAL_RCC_GPIOK_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOE, PE3_GPIO40_IO36_Pin|PE7_GPIO40_IO31_Pin|PE8_GPIO40_IO37_Pin|PE10_GPIO40_IO16_Pin
                          |PE11_GPIO40_IO18_Pin|PE13_GPIO40_IO40_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(PA7_GPIO40_IO11_GPIO_Port, PA7_GPIO40_IO11_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(PC4_GPIO40_IO13_GPIO_Port, PC4_GPIO40_IO13_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOB, PB0_GPIO40_IO38_Pin|PB1_GPIO40_IO15_Pin|PB12_BNRG_SPI2_NSS_Pin|PB15_GPIO40_IO26_Pin
                          |PB9_IMG_BRD_GPIO_PWR_EN_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(PF11_GPIO40_IO29_GPIO_Port, PF11_GPIO40_IO29_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(PE15_MTR_BRD_GPIO_RST_GPIO_Port, PE15_MTR_BRD_GPIO_RST_Pin, GPIO_PIN_SET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOD, CAN_CS_Pin|PD11_BNRG_GPIO_RST_Pin|PD1_IMU_GPIO_CS_Pin, GPIO_PIN_SET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOD, PD14_GPIO40_IO35_Pin|PD15_GPIO40_IO12_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(PG3_OCTO_P1_RST_GPIO_Port, PG3_OCTO_P1_RST_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(PG8_LED3_YELLOW_GPIO_Port, PG8_LED3_YELLOW_Pin, GPIO_PIN_SET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOC, PC7_LED2_GREEN_Pin|PC8_LED1_RED_Pin, GPIO_PIN_SET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(PA15_IMG_TOF_SPI3_NSS_GPIO_Port, PA15_IMG_TOF_SPI3_NSS_Pin, GPIO_PIN_SET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(PB4_MAG_GPIO_CS_GPIO_Port, PB4_MAG_GPIO_CS_Pin, GPIO_PIN_SET);

  /*Configure GPIO pins : PE3_GPIO40_IO36_Pin PE7_GPIO40_IO31_Pin PE8_GPIO40_IO37_Pin PE10_GPIO40_IO16_Pin
                           PE11_GPIO40_IO18_Pin PE13_GPIO40_IO40_Pin */
  GPIO_InitStruct.Pin = PE3_GPIO40_IO36_Pin|PE7_GPIO40_IO31_Pin|PE8_GPIO40_IO37_Pin|PE10_GPIO40_IO16_Pin
                          |PE11_GPIO40_IO18_Pin|PE13_GPIO40_IO40_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOE, &GPIO_InitStruct);

  /*Configure GPIO pins : PA7_GPIO40_IO11_Pin PA15_IMG_TOF_SPI3_NSS_Pin */
  GPIO_InitStruct.Pin = PA7_GPIO40_IO11_Pin|PA15_IMG_TOF_SPI3_NSS_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /*Configure GPIO pins : PC4_GPIO40_IO13_Pin PC7_LED2_GREEN_Pin PC8_LED1_RED_Pin */
  GPIO_InitStruct.Pin = PC4_GPIO40_IO13_Pin|PC7_LED2_GREEN_Pin|PC8_LED1_RED_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

  /*Configure GPIO pins : PB0_GPIO40_IO38_Pin PB1_GPIO40_IO15_Pin PB12_BNRG_SPI2_NSS_Pin PB15_GPIO40_IO26_Pin
                           PB9_IMG_BRD_GPIO_PWR_EN_Pin */
  GPIO_InitStruct.Pin = PB0_GPIO40_IO38_Pin|PB1_GPIO40_IO15_Pin|PB12_BNRG_SPI2_NSS_Pin|PB15_GPIO40_IO26_Pin
                          |PB9_IMG_BRD_GPIO_PWR_EN_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /*Configure GPIO pin : PF11_GPIO40_IO29_Pin */
  GPIO_InitStruct.Pin = PF11_GPIO40_IO29_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(PF11_GPIO40_IO29_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : PE12_BNRG_GPIO_IRQ_Pin */
  GPIO_InitStruct.Pin = PE12_BNRG_GPIO_IRQ_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_RISING;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(PE12_BNRG_GPIO_IRQ_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : PE15_MTR_BRD_GPIO_RST_Pin */
  GPIO_InitStruct.Pin = PE15_MTR_BRD_GPIO_RST_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_OD;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(PE15_MTR_BRD_GPIO_RST_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : CAN_INT_Pin */
  GPIO_InitStruct.Pin = CAN_INT_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_FALLING;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  HAL_GPIO_Init(CAN_INT_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pins : CAN_CS_Pin PD14_GPIO40_IO35_Pin PD15_GPIO40_IO12_Pin */
  GPIO_InitStruct.Pin = CAN_CS_Pin|PD14_GPIO40_IO35_Pin|PD15_GPIO40_IO12_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOD, &GPIO_InitStruct);

  /*Configure GPIO pin : PD11_BNRG_GPIO_RST_Pin */
  GPIO_InitStruct.Pin = PD11_BNRG_GPIO_RST_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_OD;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(PD11_BNRG_GPIO_RST_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pins : PG3_OCTO_P1_RST_Pin PG8_LED3_YELLOW_Pin */
  GPIO_InitStruct.Pin = PG3_OCTO_P1_RST_Pin|PG8_LED3_YELLOW_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOG, &GPIO_InitStruct);

  /*Configure GPIO pins : PG4_SW5_Pin PG5_SW4_Pin PG7_SW3_Pin */
  GPIO_InitStruct.Pin = PG4_SW5_Pin|PG5_SW4_Pin|PG7_SW3_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_RISING;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOG, &GPIO_InitStruct);

  /*Configure GPIO pin : PD1_IMU_GPIO_CS_Pin */
  GPIO_InitStruct.Pin = PD1_IMU_GPIO_CS_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(PD1_IMU_GPIO_CS_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : PB4_MAG_GPIO_CS_Pin */
  GPIO_InitStruct.Pin = PB4_MAG_GPIO_CS_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_OD;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(PB4_MAG_GPIO_CS_GPIO_Port, &GPIO_InitStruct);

  /* EXTI interrupt init*/
  HAL_NVIC_SetPriority(EXTI4_IRQn, 5, 0);
  HAL_NVIC_EnableIRQ(EXTI4_IRQn);

  HAL_NVIC_SetPriority(EXTI9_5_IRQn, 5, 0);
  HAL_NVIC_EnableIRQ(EXTI9_5_IRQn);

  HAL_NVIC_SetPriority(EXTI15_10_IRQn, 5, 0);
  HAL_NVIC_EnableIRQ(EXTI15_10_IRQn);

}

/* USER CODE BEGIN 2 */

/* USER CODE END 2 */
