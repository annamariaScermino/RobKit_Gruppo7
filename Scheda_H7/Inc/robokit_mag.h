/**
  ******************************************************************************
  * @file    robokit_mag.h
  * @brief   Simplified isolated Magnetometer driver for STEVAL-ROBKIT1-1
  *          (reuses ST BSP CUSTOM_MOTION_SENSOR & LIS2MDL on I2C1).
  ******************************************************************************
  */

#ifndef ROBOKIT_MAG_H
#define ROBOKIT_MAG_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>
#include "custom_motion_sensors.h"
#include "custom_motion_sensors_ex.h"

/**
  * @brief Magnetometer 3-axis field in milli-Gauss (mGauss).
  */
typedef CUSTOM_MOTION_SENSOR_Axes_t Robokit_MagAxes_t;

/**
  * @brief Magnetometer 3-axis raw LSB measurement.
  */
typedef CUSTOM_MOTION_SENSOR_AxesRaw_t Robokit_MagRaw_t;

/**
  * @brief Magnetometer 3-axis field in micro-Tesla (uT).
  */
typedef struct
{
  float x;
  float y;
  float z;
} Robokit_MagAxesF_t;

/**
  * @brief  Initialize and enable the LIS2MDL magnetometer on I2C1.
  * @param  odr_hz Output Data Rate in Hz (10, 20, 50, or 100; <= 0 uses 100.0f).
  * @retval BSP_ERROR_NONE (0) on success, negative BSP error code otherwise.
  */
int32_t Robokit_Mag_Init(float odr_hz);

/**
  * @brief  Enable magnetometer continuous conversion mode.
  * @retval BSP_ERROR_NONE (0) on success, negative BSP error code otherwise.
  */
int32_t Robokit_Mag_Enable(void);

/**
  * @brief  Disable magnetometer (power down).
  * @retval BSP_ERROR_NONE (0) on success, negative BSP error code otherwise.
  */
int32_t Robokit_Mag_Disable(void);

/**
  * @brief  Check if a new magnetometer sample is ready.
  * @param  ready Output flag (1 = ready, 0 = not ready).
  * @retval BSP_ERROR_NONE (0) on success, negative BSP error code otherwise.
  */
int32_t Robokit_Mag_IsDataReady(uint8_t *ready);

/**
  * @brief  Read magnetic field in milli-Gauss (mGauss).
  * @param  axes_mgauss Pointer to output structure.
  * @retval BSP_ERROR_NONE (0) on success, negative BSP error code otherwise.
  */
int32_t Robokit_Mag_Read_mgauss(Robokit_MagAxes_t *axes_mgauss);

/**
  * @brief  Read magnetic field in micro-Tesla (uT).
  * @param  axes_uT Pointer to output structure.
  * @retval BSP_ERROR_NONE (0) on success, negative BSP error code otherwise.
  */
int32_t Robokit_Mag_Read_uT(Robokit_MagAxesF_t *axes_uT);

/**
  * @brief  Read raw 16-bit magnetometer LSB values.
  * @param  raw Pointer to output structure.
  * @retval BSP_ERROR_NONE (0) on success, negative BSP error code otherwise.
  */
int32_t Robokit_Mag_ReadRaw(Robokit_MagRaw_t *raw);

/**
  * @brief  Compute uncalibrated planar magnetic heading in degrees [0, 360).
  * @note   Assumes sensor lies flat (X/Y plane). For tilt-compensated heading,
  *         use ST MotionMC/MotionEC (see app_mems.c).
  * @param  axes_mgauss Input magnetic field sample in mGauss.
  * @retval Heading angle in degrees [0, 360), or 0.0f if axes_mgauss is NULL.
  */
float Robokit_Mag_ComputeHeadingDeg(const Robokit_MagAxes_t *axes_mgauss);

#ifdef __cplusplus
}
#endif

#endif /* ROBOKIT_MAG_H */
