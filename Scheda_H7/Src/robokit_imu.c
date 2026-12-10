/**
  ******************************************************************************
  * @file    robokit_imu.c
  * @brief   Common init of the LSM6DSV16BX IMU for STEVAL-ROBKIT1-1.
  ******************************************************************************
  */

#include "robokit_imu.h"
#include <stddef.h>

#define ROBOKIT_MDPS_TO_RAD_S  1.74532925e-5f /* (pi / 180) / 1000 */
#define ROBOKIT_MG_TO_G        0.001f

static uint8_t imu_ready = 0U;

int32_t Robokit_Imu_Begin(void)
{
  int32_t ret;

  if (imu_ready != 0U)
  {
    return BSP_ERROR_NONE;
  }

  ret = CUSTOM_MOTION_SENSOR_Init(CUSTOM_LSM6DSV16BX_0, MOTION_ACCELERO | MOTION_GYRO);
  if (ret == BSP_ERROR_NONE)
  {
    imu_ready = 1U;
  }

  return ret;
}

uint8_t Robokit_Imu_IsReady(void)
{
  return imu_ready;
}

int32_t Robokit_Imu_ReadBody(Robokit_ImuBody_t *out)
{
  CUSTOM_MOTION_SENSOR_Axes_t g_mdps;
  CUSTOM_MOTION_SENSOR_Axes_t a_mg;
  float sx, sy, sz;
  int32_t ret;

  if (out == NULL)
  {
    return BSP_ERROR_WRONG_PARAM;
  }
  if (imu_ready == 0U)
  {
    return BSP_ERROR_NO_INIT;
  }

  ret = CUSTOM_MOTION_SENSOR_GetAxes(CUSTOM_LSM6DSV16BX_0, MOTION_GYRO, &g_mdps);
  if (ret != BSP_ERROR_NONE)
  {
    return ret;
  }
  ret = CUSTOM_MOTION_SENSOR_GetAxes(CUSTOM_LSM6DSV16BX_0, MOTION_ACCELERO, &a_mg);
  if (ret != BSP_ERROR_NONE)
  {
    return ret;
  }

  sx = (float)g_mdps.x * ROBOKIT_MDPS_TO_RAD_S;
  sy = (float)g_mdps.y * ROBOKIT_MDPS_TO_RAD_S;
  sz = (float)g_mdps.z * ROBOKIT_MDPS_TO_RAD_S;
  out->gx_rad_s = ROBOKIT_IMU_BODY_X(sx, sy, sz);
  out->gy_rad_s = ROBOKIT_IMU_BODY_Y(sx, sy, sz);
  out->gz_rad_s = ROBOKIT_IMU_BODY_Z(sx, sy, sz);

  sx = (float)a_mg.x * ROBOKIT_MG_TO_G;
  sy = (float)a_mg.y * ROBOKIT_MG_TO_G;
  sz = (float)a_mg.z * ROBOKIT_MG_TO_G;
  out->ax_g = ROBOKIT_IMU_BODY_X(sx, sy, sz);
  out->ay_g = ROBOKIT_IMU_BODY_Y(sx, sy, sz);
  out->az_g = ROBOKIT_IMU_BODY_Z(sx, sy, sz);

  return BSP_ERROR_NONE;
}
