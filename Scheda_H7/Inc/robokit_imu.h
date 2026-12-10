/**
  ******************************************************************************
  * @file    robokit_imu.h
  * @brief   Common init of the LSM6DSV16BX IMU (accelerometer + gyroscope)
  *          on the STEVAL-ROBKIT1-1 main board, shared I2C1 (PB6/PB7).
  *          CS on PD1 is driven high by MX_GPIO_Init (I2C mode).
  *
  *          This module owns the LSM6DSV16BX component object and talks to
  *          the X-CUBE-MEMS1 component driver directly, not through the
  *          generated CUSTOM_MOTION_SENSOR layer. So nothing here is lost
  *          when CubeMX regenerates custom_motion_sensors.c, and the I2C
  *          address can be detected at runtime (SA0 is not documented for
  *          the main board: 0xD7 is tried first, then 0xD5).
  *
  *          robokit_accel and robokit_gyro both call Robokit_Imu_Begin():
  *          the device is initialized only once, so initializing the
  *          gyroscope does not power down the accelerometer (and vice versa).
  ******************************************************************************
  */

#ifndef ROBOKIT_IMU_H
#define ROBOKIT_IMU_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>
#include "custom_motion_sensors.h"
#include "lsm6dsv16bx.h"

/*
 * Mapping from sensor axes (sx, sy, sz) to body axes (x forward, y left, z up),
 * the same convention used by the yaw estimation.
 * Identity by default: the board orientation is not given in UM3457, so it has
 * to be checked on the rover:
 *   - still and level: az ~ +1 g
 *   - nose down:       ax < 0
 *   - turning counter-clockwise seen from above: gz > 0
 * To fix a different mounting change only these three macros, e.g. rotated by
 * 90 degrees: X = (sy), Y = (-(sx)), Z = (sz).
 */
#ifndef ROBOKIT_IMU_BODY_X
#define ROBOKIT_IMU_BODY_X(sx, sy, sz)  (sx)
#endif
#ifndef ROBOKIT_IMU_BODY_Y
#define ROBOKIT_IMU_BODY_Y(sx, sy, sz)  (sy)
#endif
#ifndef ROBOKIT_IMU_BODY_Z
#define ROBOKIT_IMU_BODY_Z(sx, sy, sz)  (sz)
#endif

/**
  * @brief IMU sample in the body frame.
  */
typedef struct
{
  float gx_rad_s;
  float gy_rad_s;
  float gz_rad_s;
  float ax_g;
  float ay_g;
  float az_g;
} Robokit_ImuBody_t;

/**
  * @brief  Detect the LSM6DSV16BX (WHO_AM_I) at 0xD7 or 0xD5, initialize it
  *         and enable accelerometer and gyroscope (120 Hz, 2 g, 2000 dps).
  *         Does nothing if it has already succeeded.
  * @retval BSP_ERROR_NONE (0) on success, negative BSP error code otherwise.
  */
int32_t Robokit_Imu_Begin(void);

/**
  * @brief  1 after a successful Robokit_Imu_Begin(), 0 otherwise.
  */
uint8_t Robokit_Imu_IsReady(void);

/**
  * @brief  8-bit I2C address found by Robokit_Imu_Begin() (0 if not found).
  */
uint8_t Robokit_Imu_GetAddress(void);

/**
  * @brief  Component object, for robokit_accel and robokit_gyro.
  *         NULL until Robokit_Imu_Begin() has succeeded.
  */
LSM6DSV16BX_Object_t *Robokit_Imu_Dev(void);

/**
  * @brief  Read gyroscope and accelerometer and convert them to the body frame
  *         (rad/s and g), ready for the yaw estimation inputs.
  * @param  out Pointer to output structure.
  * @retval BSP_ERROR_NONE (0) on success, negative BSP error code otherwise.
  */
int32_t Robokit_Imu_ReadBody(Robokit_ImuBody_t *out);

#ifdef __cplusplus
}
#endif

#endif /* ROBOKIT_IMU_H */
