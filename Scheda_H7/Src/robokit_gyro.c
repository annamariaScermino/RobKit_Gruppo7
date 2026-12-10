/**
  ******************************************************************************
  * @file    robokit_gyro.c
  * @brief   Simplified isolated Gyroscope driver for STEVAL-ROBKIT1-1.
  ******************************************************************************
  */

#include "robokit_gyro.h"
#include <stddef.h>

#define ROBOKIT_GYRO_DEFAULT_ODR_HZ  120.0f
#define ROBOKIT_GYRO_DEFAULT_FS_DPS  2000
#define ROBOKIT_MDPS_TO_DPS          0.001f

int32_t Robokit_Gyro_Init(float odr_hz, int32_t fs_dps)
{
  int32_t ret;
  float target_odr = (odr_hz > 0.0f) ? odr_hz : ROBOKIT_GYRO_DEFAULT_ODR_HZ;
  int32_t target_fs = (fs_dps > 0) ? fs_dps : ROBOKIT_GYRO_DEFAULT_FS_DPS;

  ret = Robokit_Imu_Begin();
  if (ret != BSP_ERROR_NONE)
  {
    return ret;
  }

  ret = CUSTOM_MOTION_SENSOR_SetOutputDataRate(CUSTOM_LSM6DSV16BX_0, MOTION_GYRO, target_odr);
  if (ret != BSP_ERROR_NONE)
  {
    return ret;
  }

  return CUSTOM_MOTION_SENSOR_SetFullScale(CUSTOM_LSM6DSV16BX_0, MOTION_GYRO, target_fs);
}

int32_t Robokit_Gyro_Enable(void)
{
  int32_t ret = Robokit_Imu_Begin();

  if (ret != BSP_ERROR_NONE)
  {
    return ret;
  }

  return CUSTOM_MOTION_SENSOR_Enable(CUSTOM_LSM6DSV16BX_0, MOTION_GYRO);
}

int32_t Robokit_Gyro_Disable(void)
{
  return CUSTOM_MOTION_SENSOR_Disable(CUSTOM_LSM6DSV16BX_0, MOTION_GYRO);
}

int32_t Robokit_Gyro_IsDataReady(uint8_t *ready)
{
  if (ready == NULL)
  {
    return BSP_ERROR_WRONG_PARAM;
  }

  return CUSTOM_MOTION_SENSOR_Get_DRDY_Status(CUSTOM_LSM6DSV16BX_0, MOTION_GYRO, ready);
}

int32_t Robokit_Gyro_Read_mdps(Robokit_GyroAxes_t *axes_mdps)
{
  if (axes_mdps == NULL)
  {
    return BSP_ERROR_WRONG_PARAM;
  }

  return CUSTOM_MOTION_SENSOR_GetAxes(CUSTOM_LSM6DSV16BX_0, MOTION_GYRO, axes_mdps);
}

int32_t Robokit_Gyro_Read_dps(Robokit_GyroAxesF_t *axes_dps)
{
  Robokit_GyroAxes_t axes_mdps;
  int32_t ret;

  if (axes_dps == NULL)
  {
    return BSP_ERROR_WRONG_PARAM;
  }

  ret = Robokit_Gyro_Read_mdps(&axes_mdps);
  if (ret != BSP_ERROR_NONE)
  {
    return ret;
  }

  axes_dps->x = (float)axes_mdps.x * ROBOKIT_MDPS_TO_DPS;
  axes_dps->y = (float)axes_mdps.y * ROBOKIT_MDPS_TO_DPS;
  axes_dps->z = (float)axes_mdps.z * ROBOKIT_MDPS_TO_DPS;
  return BSP_ERROR_NONE;
}

int32_t Robokit_Gyro_ReadRaw(Robokit_GyroRaw_t *raw)
{
  if (raw == NULL)
  {
    return BSP_ERROR_WRONG_PARAM;
  }

  return CUSTOM_MOTION_SENSOR_GetAxesRaw(CUSTOM_LSM6DSV16BX_0, MOTION_GYRO, raw);
}
