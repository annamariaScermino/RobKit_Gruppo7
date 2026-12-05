/**
  ******************************************************************************
  * @file    robokit_tof.h
  * @brief   Simplified isolated Time-of-Flight driver for STEVAL-ROBKIT1
  *          (reuses VL53L8CX ULD API & vl53l8cx_platform on SPI3).
  ******************************************************************************
  */

#ifndef ROBOKIT_TOF_H
#define ROBOKIT_TOF_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>
#include "vl53l8cx_api.h"

/**
  * @brief  Reset, verify SPI link, initialize, configure, and start VL53L8CX ranging.
  * @param  resolution   VL53L8CX_RESOLUTION_4X4 (16) or VL53L8CX_RESOLUTION_8X8 (64).
  *                      Pass 0 to default to VL53L8CX_RESOLUTION_8X8.
  * @param  frequency_hz Ranging rate in Hz (1..60 for 4x4, 1..15 for 8x8).
  *                      Pass 0 to default to 15 Hz.
  * @retval VL53L8CX_STATUS_OK (0) on success, VL53L8CX_STATUS_* error otherwise.
  */
uint8_t Robokit_ToF_Init(uint8_t resolution, uint8_t frequency_hz);

/**
  * @brief  Start ranging measurements.
  * @retval VL53L8CX_STATUS_OK (0) on success.
  */
uint8_t Robokit_ToF_Start(void);

/**
  * @brief  Stop ranging measurements.
  * @retval VL53L8CX_STATUS_OK (0) on success.
  */
uint8_t Robokit_ToF_Stop(void);

/**
  * @brief  Poll whether a new ToF frame is ready.
  * @param  ready Output flag (1 = ready, 0 = not ready).
  * @retval VL53L8CX_STATUS_OK (0) on success.
  */
uint8_t Robokit_ToF_IsDataReady(uint8_t *ready);

/**
  * @brief  Read the latest ranging frame (call after Robokit_ToF_IsDataReady reports 1).
  * @param  results Pointer to VL53L8CX_ResultsData structure.
  * @retval VL53L8CX_STATUS_OK (0) on success.
  */
uint8_t Robokit_ToF_Read(VL53L8CX_ResultsData *results);

/**
  * @brief  Wait until a new ranging frame is ready (with timeout) and read it.
  * @param  results    Pointer to VL53L8CX_ResultsData structure.
  * @param  timeout_ms Timeout in milliseconds.
  * @retval VL53L8CX_STATUS_OK (0) on success, VL53L8CX_STATUS_TIMEOUT_ERROR on timeout.
  */
uint8_t Robokit_ToF_ReadBlocking(VL53L8CX_ResultsData *results, uint32_t timeout_ms);

/**
  * @brief  Find the closest valid target distance (mm) across all active zones.
  * @param  results    Pointer to a valid VL53L8CX_ResultsData frame.
  * @param  resolution Zone count (VL53L8CX_RESOLUTION_4X4 or VL53L8CX_RESOLUTION_8X8).
  * @retval Minimum distance in mm (>= 0), or -1 if no valid target was detected.
  */
int16_t Robokit_ToF_GetMinDistanceMm(const VL53L8CX_ResultsData *results, uint8_t resolution);

/**
  * @brief  Access the underlying VL53L8CX_Configuration instance.
  * @retval Pointer to the driver's VL53L8CX_Configuration.
  */
VL53L8CX_Configuration *Robokit_ToF_GetDevHandle(void);

#ifdef __cplusplus
}
#endif

#endif /* ROBOKIT_TOF_H */
