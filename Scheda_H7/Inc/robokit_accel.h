/**
  ******************************************************************************
  * @file    robokit_accel.h
  * @brief   Simplified isolated Accelerometer driver for STEVAL-ROBKIT1-1
  *          (reuses ST BSP CUSTOM_MOTION_SENSOR & LSM6DSV16BX on I2C1,
  *          common init in robokit_imu).
  ******************************************************************************
  */

#ifndef ROBOKIT_ACCEL_H
#define ROBOKIT_ACCEL_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>
#include "custom_motion_sensors.h"
#include "custom_motion_sensors_ex.h"
#include "robokit_imu.h"

/**
  * @brief Accelerometer 3-axis measurement in milli-g (mg).
  */
typedef CUSTOM_MOTION_SENSOR_Axes_t Robokit_AccelAxes_t;

/**
  * @brief Accelerometer 3-axis raw LSB measurement.
  */
typedef CUSTOM_MOTION_SENSOR_AxesRaw_t Robokit_AccelRaw_t;

/**
  * @brief Accelerometer 3-axis measurement in m/s^2.
  */
typedef struct
{
  float x;
  float y;
  float z;
} Robokit_AccelAxesF_t;

/**
  * @brief  Initialize and enable the LSM6DSV16BX accelerometer on I2C1.
  * @param  odr_hz Output Data Rate in Hz (e.g. 120.0f; <= 0 uses 120.0f).
  * @param  fs_g   Full-scale range in g (2, 4, 8, or 16; <= 0 uses 2).
  * @retval BSP_ERROR_NONE (0) on success, negative BSP error code otherwise.
  */
int32_t Robokit_Accel_Init(float odr_hz, int32_t fs_g);

/**
  * @brief  Enable accelerometer data output.
  * @retval BSP_ERROR_NONE (0) on success, negative BSP error code otherwise.
  */
int32_t Robokit_Accel_Enable(void);

/**
  * @brief  Disable accelerometer (power down).
  * @retval BSP_ERROR_NONE (0) on success, negative BSP error code otherwise.
  */
int32_t Robokit_Accel_Disable(void);

/**
  * @brief  Check if a new accelerometer sample is ready.
  * @param  ready Output flag (1 = ready, 0 = not ready).
  * @retval BSP_ERROR_NONE (0) on success, negative BSP error code otherwise.
  */
int32_t Robokit_Accel_IsDataReady(uint8_t *ready);

/**
  * @brief  Read acceleration in milli-g (mg).
  * @param  axes_mg Pointer to output structure.
  * @retval BSP_ERROR_NONE (0) on success, negative BSP error code otherwise.
  */
int32_t Robokit_Accel_Read_mg(Robokit_AccelAxes_t *axes_mg);

/**
  * @brief  Read acceleration in m/s^2.
  * @param  axes_mps2 Pointer to output structure.
  * @retval BSP_ERROR_NONE (0) on success, negative BSP error code otherwise.
  */
int32_t Robokit_Accel_Read_mps2(Robokit_AccelAxesF_t *axes_mps2);

/**
  * @brief  Read raw 16-bit accelerometer LSB values.
  * @param  raw Pointer to output structure.
  * @retval BSP_ERROR_NONE (0) on success, negative BSP error code otherwise.
  */
int32_t Robokit_Accel_ReadRaw(Robokit_AccelRaw_t *raw);

/**
  * @brief  Compute static roll and pitch angles (degrees) from an acceleration sample.
  * @param  axes_mg   Input acceleration sample in mg.
  * @param  roll_deg  Optional output roll angle in degrees (can be NULL).
  * @param  pitch_deg Optional output pitch angle in degrees (can be NULL).
  * @retval BSP_ERROR_NONE (0) on success, BSP_ERROR_WRONG_PARAM on NULL input.
  */
int32_t Robokit_Accel_GetTiltDeg(const Robokit_AccelAxes_t *axes_mg,
                                 float *roll_deg,
                                 float *pitch_deg);

#ifdef __cplusplus
}
#endif

#endif /* ROBOKIT_ACCEL_H */
