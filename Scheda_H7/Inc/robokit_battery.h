/**
  ******************************************************************************
  * @file    robokit_battery.h
  * @brief   Simplified isolated Battery voltage driver for STEVAL-ROBKIT1-1
  *          (reuses ADC3 Channel 4 on PF5 and scaling from bsp_misc.c).
  ******************************************************************************
  */

#ifndef ROBOKIT_BATTERY_H
#define ROBOKIT_BATTERY_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>
#include "custom_errno.h"

/**
  * @brief  Ensure ADC3 is initialized for battery measurement.
  * @retval BSP_ERROR_NONE (0) on success.
  */
int32_t Robokit_Battery_Init(void);

/**
  * @brief  Perform a single 8-bit ADC3 conversion and return the raw count (0..255).
  * @param  raw_adc Pointer to output raw ADC value.
  * @retval BSP_ERROR_NONE (0) on success, negative BSP error code otherwise.
  */
int32_t Robokit_Battery_ReadRaw(uint32_t *raw_adc);

/**
  * @brief  Measure battery pack voltage in Volts.
  * @param  voltage_v Pointer to output voltage in Volts.
  * @retval BSP_ERROR_NONE (0) on success, negative BSP error code otherwise.
  */
int32_t Robokit_Battery_ReadVoltage(float *voltage_v);

/**
  * @brief  Measure averaged battery pack voltage over multiple samples.
  * @param  samples   Number of ADC samples to average (0 defaults to 1).
  * @param  voltage_v Pointer to output averaged voltage in Volts.
  * @retval BSP_ERROR_NONE (0) on success, negative BSP error code otherwise.
  */
int32_t Robokit_Battery_ReadVoltageAvg(uint8_t samples, float *voltage_v);

/**
  * @brief  Convert battery voltage to an estimated linear state-of-charge (0..100%).
  * @param  voltage_v Measured battery voltage in Volts.
  * @param  min_v     Empty voltage threshold in Volts (e.g. 6.0f for 2S Li-Ion).
  * @param  max_v     Full voltage threshold in Volts (e.g. 8.4f for 2S Li-Ion).
  * @retval Estimated percentage [0..100].
  */
uint8_t Robokit_Battery_EstimatePercent(float voltage_v, float min_v, float max_v);

#ifdef __cplusplus
}
#endif

#endif /* ROBOKIT_BATTERY_H */
