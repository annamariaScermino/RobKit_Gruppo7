/**
  ******************************************************************************
  * @file    robokit_accel.c
  * @brief   Simplified isolated Accelerometer driver for STEVAL-ROBKIT1-1.
  ******************************************************************************
  */

#include "robokit_accel.h"
#include <math.h>
#include <stddef.h>

#define ROBOKIT_ACCEL_DEFAULT_ODR_HZ  120.0f
#define ROBOKIT_ACCEL_DEFAULT_FS_G    2
#define ROBOKIT_MG_TO_MPS2            0.00980665f
#define ROBOKIT_RAD_TO_DEG            57.2957795131f


/* Component object owned by robokit_imu; NULL before Robokit_Imu_Begin() */
static LSM6DSV16BX_Object_t *dev(void)
{
  return Robokit_Imu_Dev();
}

static int32_t to_bsp(int32_t component_ret)
{
  return (component_ret == LSM6DSV16BX_OK) ? BSP_ERROR_NONE : BSP_ERROR_COMPONENT_FAILURE;
}

int32_t Robokit_Accel_Init(float odr_hz, int32_t fs_g)
{
  int32_t ret;
  float target_odr = (odr_hz > 0.0f) ? odr_hz : ROBOKIT_ACCEL_DEFAULT_ODR_HZ;
  int32_t target_fs = (fs_g > 0) ? fs_g : ROBOKIT_ACCEL_DEFAULT_FS_G;

  ret = Robokit_Imu_Begin();
  if (ret != BSP_ERROR_NONE)
  {
    return ret;
  }

  ret = to_bsp(LSM6DSV16BX_ACC_SetOutputDataRate(dev(), target_odr));
  if (ret != BSP_ERROR_NONE)
  {
    return ret;
  }

  return to_bsp(LSM6DSV16BX_ACC_SetFullScale(dev(), target_fs));
}

int32_t Robokit_Accel_Enable(void)
{
  int32_t ret = Robokit_Imu_Begin();

  if (ret != BSP_ERROR_NONE)
  {
    return ret;
  }

  return to_bsp(LSM6DSV16BX_ACC_Enable(dev()));
}

int32_t Robokit_Accel_Disable(void)
{
  if (dev() == NULL)
  {
    return BSP_ERROR_NO_INIT;
  }

  return to_bsp(LSM6DSV16BX_ACC_Disable(dev()));
}

int32_t Robokit_Accel_IsDataReady(uint8_t *ready)
{
  if (ready == NULL)
  {
    return BSP_ERROR_WRONG_PARAM;
  }

  if (dev() == NULL)
  {
    return BSP_ERROR_NO_INIT;
  }

  return to_bsp(LSM6DSV16BX_ACC_Get_DRDY_Status(dev(), ready));
}

int32_t Robokit_Accel_Read_mg(Robokit_AccelAxes_t *axes_mg)
{
  LSM6DSV16BX_Axes_t v;

  if (axes_mg == NULL)
  {
    return BSP_ERROR_WRONG_PARAM;
  }

  if (dev() == NULL)
  {
    return BSP_ERROR_NO_INIT;
  }
  if (LSM6DSV16BX_ACC_GetAxes(dev(), &v) != LSM6DSV16BX_OK)
  {
    return BSP_ERROR_COMPONENT_FAILURE;
  }

  axes_mg->x = v.x;
  axes_mg->y = v.y;
  axes_mg->z = v.z;
  return BSP_ERROR_NONE;
}

int32_t Robokit_Accel_Read_mps2(Robokit_AccelAxesF_t *axes_mps2)
{
  Robokit_AccelAxes_t axes_mg;
  int32_t ret;

  if (axes_mps2 == NULL)
  {
    return BSP_ERROR_WRONG_PARAM;
  }

  ret = Robokit_Accel_Read_mg(&axes_mg);
  if (ret != BSP_ERROR_NONE)
  {
    return ret;
  }

  axes_mps2->x = (float)axes_mg.x * ROBOKIT_MG_TO_MPS2;
  axes_mps2->y = (float)axes_mg.y * ROBOKIT_MG_TO_MPS2;
  axes_mps2->z = (float)axes_mg.z * ROBOKIT_MG_TO_MPS2;
  return BSP_ERROR_NONE;
}

int32_t Robokit_Accel_ReadRaw(Robokit_AccelRaw_t *raw)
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
  if (LSM6DSV16BX_ACC_GetAxesRaw(dev(), &v) != LSM6DSV16BX_OK)
  {
    return BSP_ERROR_COMPONENT_FAILURE;
  }

  raw->x = v.x;
  raw->y = v.y;
  raw->z = v.z;
  return BSP_ERROR_NONE;
}

int32_t Robokit_Accel_GetTiltDeg(const Robokit_AccelAxes_t *axes_mg,
                                 float *roll_deg,
                                 float *pitch_deg)
{
  float ax, ay, az;

  if (axes_mg == NULL)
  {
    return BSP_ERROR_WRONG_PARAM;
  }

  ax = (float)axes_mg->x;
  ay = (float)axes_mg->y;
  az = (float)axes_mg->z;

  if (roll_deg != NULL)
  {
    *roll_deg = atan2f(ay, az) * ROBOKIT_RAD_TO_DEG;
  }

  if (pitch_deg != NULL)
  {
    *pitch_deg = atan2f(-ax, sqrtf((ay * ay) + (az * az))) * ROBOKIT_RAD_TO_DEG;
  }

  return BSP_ERROR_NONE;
}
