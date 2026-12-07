/**
  ******************************************************************************
  * @file    robokit_tof.c
  * @brief   Simplified isolated Time-of-Flight driver for STEVAL-ROBKIT1.
  ******************************************************************************
  */

#include "robokit_tof.h"
#include "stm32h7xx_hal.h"
#include <stddef.h>

#define ROBOKIT_TOF_DEFAULT_RES   VL53L8CX_RESOLUTION_8X8
#define ROBOKIT_TOF_DEFAULT_FREQ  15U

static VL53L8CX_Configuration s_tof_dev;
static uint8_t s_tof_resolution = ROBOKIT_TOF_DEFAULT_RES;

uint8_t Robokit_ToF_Init(uint8_t resolution, uint8_t frequency_hz)
{
  uint8_t status;
  uint8_t is_alive = 0U;
  uint8_t target_res = (resolution == VL53L8CX_RESOLUTION_4X4 || resolution == VL53L8CX_RESOLUTION_8X8)
                       ? resolution
                       : ROBOKIT_TOF_DEFAULT_RES;
  uint8_t target_freq = (frequency_hz > 0U) ? frequency_hz : ROBOKIT_TOF_DEFAULT_FREQ;

  VL53L8CX_Reset_Sensor(&(s_tof_dev.platform));

  status = vl53l8cx_is_alive(&s_tof_dev, &is_alive);
  if ((status != VL53L8CX_STATUS_OK) || (is_alive == 0U))
  {
    return (status != VL53L8CX_STATUS_OK) ? status : VL53L8CX_STATUS_ERROR;
  }

  status = vl53l8cx_init(&s_tof_dev);
  if (status != VL53L8CX_STATUS_OK)
  {
    return status;
  }

  status = vl53l8cx_set_resolution(&s_tof_dev, target_res);
  if (status != VL53L8CX_STATUS_OK)
  {
    return status;
  }
  s_tof_resolution = target_res;

  status = vl53l8cx_set_ranging_frequency_hz(&s_tof_dev, target_freq);
  if (status != VL53L8CX_STATUS_OK)
  {
    return status;
  }

  status = vl53l8cx_set_ranging_mode(&s_tof_dev, VL53L8CX_RANGING_MODE_AUTONOMOUS);
  if (status != VL53L8CX_STATUS_OK)
  {
    return status;
  }

  return vl53l8cx_start_ranging(&s_tof_dev);
}

uint8_t Robokit_ToF_Start(void)
{
  return vl53l8cx_start_ranging(&s_tof_dev);
}

uint8_t Robokit_ToF_Stop(void)
{
  return vl53l8cx_stop_ranging(&s_tof_dev);
}

uint8_t Robokit_ToF_IsDataReady(uint8_t *ready)
{
  if (ready == NULL)
  {
    return VL53L8CX_STATUS_INVALID_PARAM;
  }

  return vl53l8cx_check_data_ready(&s_tof_dev, ready);
}

uint8_t Robokit_ToF_Read(VL53L8CX_ResultsData *results)
{
  if (results == NULL)
  {
    return VL53L8CX_STATUS_INVALID_PARAM;
  }

  return vl53l8cx_get_ranging_data(&s_tof_dev, results);
}

uint8_t Robokit_ToF_ReadBlocking(VL53L8CX_ResultsData *results, uint32_t timeout_ms)
{
  uint32_t start_tick = HAL_GetTick();
  uint8_t ready = 0U;
  uint8_t status;

  if (results == NULL)
  {
    return VL53L8CX_STATUS_INVALID_PARAM;
  }

  while ((HAL_GetTick() - start_tick) <= timeout_ms)
  {
    status = vl53l8cx_check_data_ready(&s_tof_dev, &ready);
    if (status != VL53L8CX_STATUS_OK)
    {
      return status;
    }

    if (ready != 0U)
    {
      return vl53l8cx_get_ranging_data(&s_tof_dev, results);
    }

    HAL_Delay(2);
  }

  return VL53L8CX_STATUS_TIMEOUT_ERROR;
}

int16_t Robokit_ToF_GetMinDistanceMm(const VL53L8CX_ResultsData *results, uint8_t resolution)
{
  uint8_t zones;
  int16_t min_mm = -1;

  if (results == NULL)
  {
    return -1;
  }

  zones = (resolution > 0U) ? resolution : s_tof_resolution;
  if (zones > VL53L8CX_RESOLUTION_8X8)
  {
    zones = VL53L8CX_RESOLUTION_8X8;
  }

  for (uint8_t z = 0U; z < zones; z++)
  {
    uint32_t idx = (uint32_t)z * VL53L8CX_NB_TARGET_PER_ZONE;
    uint8_t target_status = results->target_status[idx];

    /* VL53L8CX valid ranging statuses: 5 (valid) or 9 (valid with large pulse) */
    if ((results->nb_target_detected[z] > 0U) &&
        ((target_status == 5U) || (target_status == 9U)))
    {
      int16_t dist = results->distance_mm[idx];
      if ((dist >= 0) && ((min_mm < 0) || (dist < min_mm)))
      {
        min_mm = dist;
      }
    }
  }

  return min_mm;
}

VL53L8CX_Configuration *Robokit_ToF_GetDevHandle(void)
{
  return &s_tof_dev;
}
