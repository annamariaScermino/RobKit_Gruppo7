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

static LSM6DSV16BX_Object_t imu_obj;
static uint8_t imu_ready = 0U;
static uint8_t imu_addr = 0U;

/* Register the bus at the given address and check WHO_AM_I */
static int32_t imu_probe(uint8_t address)
{
  LSM6DSV16BX_IO_t io_ctx;
  uint8_t id;

  /* Bus functions come from custom_mems_conf.h, i.e. from the .ioc (I2C1) */
  io_ctx.BusType  = LSM6DSV16BX_I2C_BUS;
  io_ctx.Address  = address;
  io_ctx.Init     = CUSTOM_LSM6DSV16BX_0_I2C_Init;
  io_ctx.DeInit   = CUSTOM_LSM6DSV16BX_0_I2C_DeInit;
  io_ctx.ReadReg  = CUSTOM_LSM6DSV16BX_0_I2C_ReadReg;
  io_ctx.WriteReg = CUSTOM_LSM6DSV16BX_0_I2C_WriteReg;
  io_ctx.GetTick  = BSP_GetTick;
  io_ctx.Delay    = HAL_Delay;

  if (LSM6DSV16BX_RegisterBusIO(&imu_obj, &io_ctx) != LSM6DSV16BX_OK)
  {
    return BSP_ERROR_UNKNOWN_COMPONENT;
  }
  if (LSM6DSV16BX_Set_Mem_Bank(&imu_obj, (uint8_t)LSM6DSV16BX_MAIN_MEM_BANK) != LSM6DSV16BX_OK)
  {
    return BSP_ERROR_UNKNOWN_COMPONENT;
  }
  if (LSM6DSV16BX_ReadID(&imu_obj, &id) != LSM6DSV16BX_OK)
  {
    return BSP_ERROR_UNKNOWN_COMPONENT;
  }
  if (id != (uint8_t)LSM6DSV16BX_ID)
  {
    return BSP_ERROR_UNKNOWN_COMPONENT;
  }
  return BSP_ERROR_NONE;
}

int32_t Robokit_Imu_Begin(void)
{
  if (imu_ready != 0U)
  {
    return BSP_ERROR_NONE;
  }

  /* SA0 level is not documented for the main board: try 0xD7 (SA0 = VDD), then 0xD5 (SA0 = GND) */
  if (imu_probe(LSM6DSV16BX_I2C_ADD_H) == BSP_ERROR_NONE)
  {
    imu_addr = LSM6DSV16BX_I2C_ADD_H;
  }
  else if (imu_probe(LSM6DSV16BX_I2C_ADD_L) == BSP_ERROR_NONE)
  {
    imu_addr = LSM6DSV16BX_I2C_ADD_L;
  }
  else
  {
    imu_addr = 0U;
    return BSP_ERROR_UNKNOWN_COMPONENT;
  }

  if (LSM6DSV16BX_Init(&imu_obj) != LSM6DSV16BX_OK)
  {
    return BSP_ERROR_COMPONENT_FAILURE;
  }
  if (LSM6DSV16BX_ACC_Enable(&imu_obj) != LSM6DSV16BX_OK)
  {
    return BSP_ERROR_COMPONENT_FAILURE;
  }
  if (LSM6DSV16BX_GYRO_Enable(&imu_obj) != LSM6DSV16BX_OK)
  {
    return BSP_ERROR_COMPONENT_FAILURE;
  }

  imu_ready = 1U;
  return BSP_ERROR_NONE;
}

uint8_t Robokit_Imu_IsReady(void)
{
  return imu_ready;
}

uint8_t Robokit_Imu_GetAddress(void)
{
  return imu_addr;
}

LSM6DSV16BX_Object_t *Robokit_Imu_Dev(void)
{
  return (imu_ready != 0U) ? &imu_obj : NULL;
}

int32_t Robokit_Imu_ReadBody(Robokit_ImuBody_t *out)
{
  LSM6DSV16BX_Axes_t g_mdps;
  LSM6DSV16BX_Axes_t a_mg;
  float sx, sy, sz;

  if (out == NULL)
  {
    return BSP_ERROR_WRONG_PARAM;
  }
  if (imu_ready == 0U)
  {
    return BSP_ERROR_NO_INIT;
  }

  if (LSM6DSV16BX_GYRO_GetAxes(&imu_obj, &g_mdps) != LSM6DSV16BX_OK)
  {
    return BSP_ERROR_COMPONENT_FAILURE;
  }
  if (LSM6DSV16BX_ACC_GetAxes(&imu_obj, &a_mg) != LSM6DSV16BX_OK)
  {
    return BSP_ERROR_COMPONENT_FAILURE;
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
