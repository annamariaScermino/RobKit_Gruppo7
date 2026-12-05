/**
  ******************************************************************************
  * @file    robokit_mag.c
  * @brief   Simplified isolated Magnetometer driver for STEVAL-ROBKIT1-1.
  ******************************************************************************
  */

#include "robokit_mag.h"
#include <math.h>
#include <stddef.h>

#define ROBOKIT_MAG_DEFAULT_ODR_HZ  100.0f
#define ROBOKIT_MGAUSS_TO_UT        0.1f
#define ROBOKIT_RAD_TO_DEG          57.2957795131f

int32_t Robokit_Mag_Init(float odr_hz)
{
  int32_t ret;
  float target_odr = (odr_hz > 0.0f) ? odr_hz : ROBOKIT_MAG_DEFAULT_ODR_HZ;

  ret = CUSTOM_MOTION_SENSOR_Init(CUSTOM_LIS2MDL_0, MOTION_MAGNETO);
  if (ret != BSP_ERROR_NONE)
  {
    return ret;
  }

  return CUSTOM_MOTION_SENSOR_SetOutputDataRate(CUSTOM_LIS2MDL_0, MOTION_MAGNETO, target_odr);
}

int32_t Robokit_Mag_Enable(void)
{
  return CUSTOM_MOTION_SENSOR_Enable(CUSTOM_LIS2MDL_0, MOTION_MAGNETO);
}

int32_t Robokit_Mag_Disable(void)
{
  return CUSTOM_MOTION_SENSOR_Disable(CUSTOM_LIS2MDL_0, MOTION_MAGNETO);
}

int32_t Robokit_Mag_IsDataReady(uint8_t *ready)
{
  if (ready == NULL)
  {
    return BSP_ERROR_WRONG_PARAM;
  }

  return CUSTOM_MOTION_SENSOR_Get_DRDY_Status(CUSTOM_LIS2MDL_0, MOTION_MAGNETO, ready);
}

int32_t Robokit_Mag_Read_mgauss(Robokit_MagAxes_t *axes_mgauss)
{
  if (axes_mgauss == NULL)
  {
    return BSP_ERROR_WRONG_PARAM;
  }

  return CUSTOM_MOTION_SENSOR_GetAxes(CUSTOM_LIS2MDL_0, MOTION_MAGNETO, axes_mgauss);
}

int32_t Robokit_Mag_Read_uT(Robokit_MagAxesF_t *axes_uT)
{
  Robokit_MagAxes_t axes_mgauss;
  int32_t ret;

  if (axes_uT == NULL)
  {
    return BSP_ERROR_WRONG_PARAM;
  }

  ret = Robokit_Mag_Read_mgauss(&axes_mgauss);
  if (ret != BSP_ERROR_NONE)
  {
    return ret;
  }

  axes_uT->x = (float)axes_mgauss.x * ROBOKIT_MGAUSS_TO_UT;
  axes_uT->y = (float)axes_mgauss.y * ROBOKIT_MGAUSS_TO_UT;
  axes_uT->z = (float)axes_mgauss.z * ROBOKIT_MGAUSS_TO_UT;
  return BSP_ERROR_NONE;
}

int32_t Robokit_Mag_ReadRaw(Robokit_MagRaw_t *raw)
{
  if (raw == NULL)
  {
    return BSP_ERROR_WRONG_PARAM;
  }

  return CUSTOM_MOTION_SENSOR_GetAxesRaw(CUSTOM_LIS2MDL_0, MOTION_MAGNETO, raw);
}

float Robokit_Mag_ComputeHeadingDeg(const Robokit_MagAxes_t *axes_mgauss)
{
  float heading_deg;

  if (axes_mgauss == NULL)
  {
    return 0.0f;
  }

  heading_deg = atan2f((float)axes_mgauss->y, (float)axes_mgauss->x) * ROBOKIT_RAD_TO_DEG;
  if (heading_deg < 0.0f)
  {
    heading_deg += 360.0f;
  }

  return heading_deg;
}
