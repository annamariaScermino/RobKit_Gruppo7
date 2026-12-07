/**
  ******************************************************************************
  * @file    robokit_battery.c
  * @brief   Simplified isolated Battery voltage driver for STEVAL-ROBKIT1-1.
  ******************************************************************************
  */

#include "robokit_battery.h"
#include "stm32h7xx_hal.h"
#include <stddef.h>

extern ADC_HandleTypeDef hadc3;
void MX_ADC3_Init(void);

#define ROBOKIT_BATT_VREF_V        3.3f
#define ROBOKIT_BATT_ADC_SCALE     256.0f   /* ADC3 configured as 8-bit in adc.c */
#define ROBOKIT_BATT_VOLT_FACTOR   2.6f     /* Voltage divider ratio from bsp_misc.c */
#define ROBOKIT_BATT_TIMEOUT_MS    500U

int32_t Robokit_Battery_Init(void)
{
  if (HAL_ADC_GetState(&hadc3) == HAL_ADC_STATE_RESET)
  {
    MX_ADC3_Init();
  }

  return BSP_ERROR_NONE;
}

int32_t Robokit_Battery_ReadRaw(uint32_t *raw_adc)
{
  HAL_StatusTypeDef hal_status;

  if (raw_adc == NULL)
  {
    return BSP_ERROR_WRONG_PARAM;
  }

  hal_status = HAL_ADC_Start(&hadc3);
  if (hal_status != HAL_OK)
  {
    return BSP_ERROR_PERIPH_FAILURE;
  }

  hal_status = HAL_ADC_PollForConversion(&hadc3, ROBOKIT_BATT_TIMEOUT_MS);
  if (hal_status != HAL_OK)
  {
    (void)HAL_ADC_Stop(&hadc3);
    return BSP_ERROR_PERIPH_FAILURE;
  }

  *raw_adc = HAL_ADC_GetValue(&hadc3);
  (void)HAL_ADC_Stop(&hadc3);

  return BSP_ERROR_NONE;
}

int32_t Robokit_Battery_ReadVoltage(float *voltage_v)
{
  uint32_t raw = 0U;
  int32_t ret;

  if (voltage_v == NULL)
  {
    return BSP_ERROR_WRONG_PARAM;
  }

  ret = Robokit_Battery_ReadRaw(&raw);
  if (ret != BSP_ERROR_NONE)
  {
    return ret;
  }

  *voltage_v = ((float)raw * (ROBOKIT_BATT_VREF_V / ROBOKIT_BATT_ADC_SCALE)) * ROBOKIT_BATT_VOLT_FACTOR;
  return BSP_ERROR_NONE;
}

int32_t Robokit_Battery_ReadVoltageAvg(uint8_t samples, float *voltage_v)
{
  uint8_t count = (samples > 0U) ? samples : 1U;
  float sum = 0.0f;
  float single_v = 0.0f;
  int32_t ret;

  if (voltage_v == NULL)
  {
    return BSP_ERROR_WRONG_PARAM;
  }

  for (uint8_t i = 0U; i < count; i++)
  {
    ret = Robokit_Battery_ReadVoltage(&single_v);
    if (ret != BSP_ERROR_NONE)
    {
      return ret;
    }
    sum += single_v;
  }

  *voltage_v = sum / (float)count;
  return BSP_ERROR_NONE;
}

uint8_t Robokit_Battery_EstimatePercent(float voltage_v, float min_v, float max_v)
{
  float pct;

  if (max_v <= min_v)
  {
    return 0U;
  }

  if (voltage_v <= min_v)
  {
    return 0U;
  }
  if (voltage_v >= max_v)
  {
    return 100U;
  }

  pct = ((voltage_v - min_v) / (max_v - min_v)) * 100.0f;
  return (uint8_t)(pct + 0.5f);
}
