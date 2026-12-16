/**
  ******************************************************************************
  * @file    robokit_ultrasonic.h
  * @brief   Non-blocking 4-channel ultrasonic driver (TIM3 Input Capture) for STM32G4.
  ******************************************************************************
  */

#ifndef ROBOKIT_ULTRASONIC_H
#define ROBOKIT_ULTRASONIC_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>
#include "stm32g4xx_hal.h"

#define ROBOKIT_US_COUNT         (4U)

#define ROBOKIT_US_OK            (0)
#define ROBOKIT_US_ERR_PARAM     (-1)
#define ROBOKIT_US_ERR_NO_INIT   (-2)
#define ROBOKIT_US_ERR_TIM       (-3)
#define ROBOKIT_US_ERR_INVALID   (-4)

typedef struct
{
  float    dist_cm[ROBOKIT_US_COUNT];      /**< Distanza in cm (-1.0 se timeout/non valida) */
  uint16_t echo_us[ROBOKIT_US_COUNT];      /**< Durata impulso ECHO in microsecondi */
  uint8_t  valid[ROBOKIT_US_COUNT];        /**< 1 se ultima misura valida, 0 altrimenti */
  uint32_t ok_cnt[ROBOKIT_US_COUNT];       /**< Misure valide accumulate */
  uint32_t timeout_cnt[ROBOKIT_US_COUNT];  /**< Timeout o misure fuori range */
} RobokitUsData;

extern volatile RobokitUsData g_us_data;

/**
  * @brief  Configure TIM3 at 1 MHz (1 us/tick), enable TIM3 IRQ and initialize
  *         the 4 ultrasonic channels. TIM3 must already be initialized by CubeMX.
  * @param  htim Pointer to the TIM3 handle.
  * @retval ROBOKIT_US_OK (0) on success, negative error code otherwise.
  */
int32_t Robokit_Ultrasonic_Init(TIM_HandleTypeDef *htim);

/**
  * @brief  Non-blocking round-robin polling of the 4 ultrasonic sensors.
  *         Call continuously in while(1) with HAL_GetTick().
  * @param  now_ms Current millisecond tick from HAL_GetTick().
  */
void Robokit_Ultrasonic_Poll(uint32_t now_ms);

/**
  * @brief  Get the latest valid distance in cm for sensor index [0..3].
  * @param  index   Sensor index (0 = US1 .. 3 = US4).
  * @param  dist_cm Output distance in centimeters.
  * @retval ROBOKIT_US_OK (0) if valid, negative error code otherwise.
  */
int32_t Robokit_Ultrasonic_Get_Cm(uint8_t index, float *dist_cm);

#ifdef __cplusplus
}
#endif

#endif /* ROBOKIT_ULTRASONIC_H */
