/**
  ******************************************************************************
  * @file    robokit_temp.h
  * @brief   Internal die temperature driver for STM32G4.
  ******************************************************************************
  */

#ifndef ROBOKIT_TEMP_H
#define ROBOKIT_TEMP_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>
#include "stm32g4xx_hal.h"

#define ROBOKIT_TEMP_OK            (0)
#define ROBOKIT_TEMP_ERR_PARAM     (-1)
#define ROBOKIT_TEMP_ERR_NO_INIT   (-2)
#define ROBOKIT_TEMP_ERR_ADC       (-3)

/**
  * @brief  Calibrate the given ADC for the STM32G4 internal temperature sensor.
  *         The ADC itself must already be initialized by CubeMX.
  * @param  hadc Pointer to the ADC handle configured with the temperature sensor channel.
  * @retval ROBOKIT_TEMP_OK (0) on success, negative error code otherwise.
  */
int32_t Robokit_Temp_Init(ADC_HandleTypeDef *hadc);

/**
  * @brief  Read the STM32G4 internal die temperature in degrees Celsius.
  * @param  temp_c Output temperature in degrees Celsius.
  * @retval ROBOKIT_TEMP_OK (0) on success, negative error code otherwise.
  */
int32_t Robokit_Temp_Read_C(float *temp_c);

#ifdef __cplusplus
}
#endif

#endif /* ROBOKIT_TEMP_H */
