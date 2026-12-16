/**
 * @file    stm32h7xx_hal.h (stub, solo per i test sul PC)
 * @brief   Tipi minimi della HAL STM32H7 richiesti da custom_bus.h e
 *          custom_mems_conf.h durante i test software sul PC.
 */
#ifndef STM32H7XX_HAL_H
#define STM32H7XX_HAL_H

#include <stdint.h>

#ifndef USE_HAL_I2C_REGISTER_CALLBACKS
#define USE_HAL_I2C_REGISTER_CALLBACKS  0U
#endif

typedef enum
{
  HAL_OK      = 0x00U,
  HAL_ERROR   = 0x01U,
  HAL_BUSY    = 0x02U,
  HAL_TIMEOUT = 0x03U
} HAL_StatusTypeDef;

typedef struct
{
  int dummy;
} I2C_HandleTypeDef;

void HAL_Delay(uint32_t Delay);

#endif /* STM32H7XX_HAL_H */
