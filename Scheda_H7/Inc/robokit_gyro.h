/**
  ******************************************************************************
  * @file    robokit_gyro.h
  * @brief   Simplified isolated Gyroscope driver for STEVAL-ROBKIT1-1
  *          (reuses ST BSP CUSTOM_MOTION_SENSOR & LSM6DSV16BX on I2C1,
  *          common init in robokit_imu).
  ******************************************************************************
  */

#ifndef ROBOKIT_GYRO_H
#define ROBOKIT_GYRO_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>
#include "custom_motion_sensors.h"
#include "custom_motion_sensors_ex.h"
#include "robokit_imu.h"

/**
  * @brief Gyroscope 3-axis angular rate in milli-degrees per second (mdps).
  */
typedef CUSTOM_MOTION_SENSOR_Axes_t Robokit_GyroAxes_t;

/**
  * @brief Gyroscope 3-axis raw LSB measurement.
  */
typedef CUSTOM_MOTION_SENSOR_AxesRaw_t Robokit_GyroRaw_t;

/**
  * @brief Gyroscope 3-axis angular rate in degrees per second (dps).
  */
typedef struct
{
  float x;
  float y;
  float z;
} Robokit_GyroAxesF_t;

/**
  * @brief  Initialize and enable the LSM6DSV16BX gyroscope on I2C1.
  * @param  odr_hz Output Data Rate in Hz (e.g. 120.0f; <= 0 uses 120.0f).
  * @param  fs_dps Full-scale range in dps (125, 250, 500, 1000, 2000, 4000; <= 0 uses 2000).
  * @retval BSP_ERROR_NONE (0) on success, negative BSP error code otherwise.
  */
int32_t Robokit_Gyro_Init(float odr_hz, int32_t fs_dps);

/**
  * @brief  Enable gyroscope data output.
  * @retval BSP_ERROR_NONE (0) on success, negative BSP error code otherwise.
  */
int32_t Robokit_Gyro_Enable(void);

/**
  * @brief  Disable gyroscope (power down).
  * @retval BSP_ERROR_NONE (0) on success, negative BSP error code otherwise.
  */
int32_t Robokit_Gyro_Disable(void);

/**
  * @brief  Check if a new gyroscope sample is ready.
  * @param  ready Output flag (1 = ready, 0 = not ready).
  * @retval BSP_ERROR_NONE (0) on success, negative BSP error code otherwise.
  */
int32_t Robokit_Gyro_IsDataReady(uint8_t *ready);

/**
  * @brief  Read angular rate in milli-degrees per second (mdps).
  * @param  axes_mdps Pointer to output structure.
  * @retval BSP_ERROR_NONE (0) on success, negative BSP error code otherwise.
  */
int32_t Robokit_Gyro_Read_mdps(Robokit_GyroAxes_t *axes_mdps);

/**
  * @brief  Read angular rate in degrees per second (dps).
  * @param  axes_dps Pointer to output structure.
  * @retval BSP_ERROR_NONE (0) on success, negative BSP error code otherwise.
  */
int32_t Robokit_Gyro_Read_dps(Robokit_GyroAxesF_t *axes_dps);

/**
  * @brief  Read raw 16-bit gyroscope LSB values.
  * @param  raw Pointer to output structure.
  * @retval BSP_ERROR_NONE (0) on success, negative BSP error code otherwise.
  */
int32_t Robokit_Gyro_ReadRaw(Robokit_GyroRaw_t *raw);

#ifdef __cplusplus
}
#endif

#endif /* ROBOKIT_GYRO_H */
