/**
  ******************************************************************************
  * @file    robokit_temp.c
  * @brief   Internal die temperature driver for STM32G4.
  ******************************************************************************
  */

#include "robokit_temp.h"
#include <stddef.h>

#define ROBOKIT_TEMP_VDDA_MV        (3300U)
#define ROBOKIT_TEMP_ADC_TIMEOUT_MS (100U)

static ADC_HandleTypeDef *temp_hadc = NULL;
static uint8_t temp_initialized = 0U;

int32_t Robokit_Temp_Init(ADC_HandleTypeDef *hadc)
{
  if (hadc == NULL)
  {
    return ROBOKIT_TEMP_ERR_PARAM;
  }

  if (temp_initialized != 0U)
  {
    return ROBOKIT_TEMP_OK;
  }

  if (HAL_ADCEx_Calibration_Start(hadc, ADC_SINGLE_ENDED) != HAL_OK)
  {
    return ROBOKIT_TEMP_ERR_ADC;
  }

  temp_hadc = hadc;
  temp_initialized = 1U;
  return ROBOKIT_TEMP_OK;
}

int32_t Robokit_Temp_Read_C(float *temp_c)
{
  uint32_t raw_adc = 0U;

  if (temp_c == NULL)
  {
    return ROBOKIT_TEMP_ERR_PARAM;
  }

  if (temp_initialized == 0U || temp_hadc == NULL)
  {
    return ROBOKIT_TEMP_ERR_NO_INIT;
  }

  if (HAL_ADC_Start(temp_hadc) != HAL_OK)
  {
    return ROBOKIT_TEMP_ERR_ADC;
  }

  if (HAL_ADC_PollForConversion(temp_hadc, ROBOKIT_TEMP_ADC_TIMEOUT_MS) != HAL_OK)
  {
    (void)HAL_ADC_Stop(temp_hadc);
    return ROBOKIT_TEMP_ERR_ADC;
  }

  raw_adc = HAL_ADC_GetValue(temp_hadc);
  (void)HAL_ADC_Stop(temp_hadc);

  *temp_c = (float)__LL_ADC_CALC_TEMPERATURE(ROBOKIT_TEMP_VDDA_MV, raw_adc, ADC_RESOLUTION_12B);
  return ROBOKIT_TEMP_OK;
}
