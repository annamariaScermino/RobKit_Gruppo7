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


/* Component object owned by robokit_imu; NULL before Robokit_Imu_Begin() */
static LSM6DSV16BX_Object_t *dev(void)
{
  return Robokit_Imu_Dev();
}

static int32_t to_bsp(int32_t component_ret)
{
  return (component_ret == LSM6DSV16BX_OK) ? BSP_ERROR_NONE : BSP_ERROR_COMPONENT_FAILURE;
}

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

  ret = to_bsp(LSM6DSV16BX_GYRO_SetOutputDataRate(dev(), target_odr));
  if (ret != BSP_ERROR_NONE)
  {
    return ret;
  }

  return to_bsp(LSM6DSV16BX_GYRO_SetFullScale(dev(), target_fs));
}

int32_t Robokit_Gyro_Enable(void)
{
  int32_t ret = Robokit_Imu_Begin();

  if (ret != BSP_ERROR_NONE)
  {
    return ret;
  }

  return to_bsp(LSM6DSV16BX_GYRO_Enable(dev()));
}

int32_t Robokit_Gyro_Disable(void)
{
  if (dev() == NULL)
  {
    return BSP_ERROR_NO_INIT;
  }

  return to_bsp(LSM6DSV16BX_GYRO_Disable(dev()));
}

int32_t Robokit_Gyro_IsDataReady(uint8_t *ready)
{
  if (ready == NULL)
  {
    return BSP_ERROR_WRONG_PARAM;
  }

  if (dev() == NULL)
  {
    return BSP_ERROR_NO_INIT;
  }

  return to_bsp(LSM6DSV16BX_GYRO_Get_DRDY_Status(dev(), ready));
}

int32_t Robokit_Gyro_Read_mdps(Robokit_GyroAxes_t *axes_mdps)
{
  LSM6DSV16BX_Axes_t v;

  if (axes_mdps == NULL)
  {
    return BSP_ERROR_WRONG_PARAM;
  }

  if (dev() == NULL)
  {
    return BSP_ERROR_NO_INIT;
  }
  if (LSM6DSV16BX_GYRO_GetAxes(dev(), &v) != LSM6DSV16BX_OK)
  {
    return BSP_ERROR_COMPONENT_FAILURE;
  }

  axes_mdps->x = v.x;
  axes_mdps->y = v.y;
  axes_mdps->z = v.z;
  return BSP_ERROR_NONE;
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
  LSM6DSV16BX_AxesRaw_t v;

  if (raw == NULL)
  {
    return BSP_ERROR_WRONG_PARAM;
  }

  if (dev() == NULL)
  {
    return BSP_ERROR_NO_INIT;
  }
  if (LSM6DSV16BX_GYRO_GetAxesRaw(dev(), &v) != LSM6DSV16BX_OK)
  {
    return BSP_ERROR_COMPONENT_FAILURE;
  }

  raw->x = v.x;
  raw->y = v.y;
  raw->z = v.z;
  return BSP_ERROR_NONE;
}
