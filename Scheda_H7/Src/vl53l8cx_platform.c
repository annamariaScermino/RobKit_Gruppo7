/**
******************************************************************************
* @file    vl53l8cx_platform.c
* @brief   This file is the platform file for time of flight sensor
******************************************************************************
* @attention
*
* Copyright (c) 2023 STMicroelectronics.
* All rights reserved.
*
* This software is licensed under terms that can be found in the LICENSE file
* in the root directory of this software component.
* If no LICENSE file comes with this software, it is provided AS-IS.
*
******************************************************************************
*/
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "vl53l8cx_platform.h"
#include "cmsis_os2.h"

/* Global variables ----------------------------------------------------------*/
/* Private typedef -----------------------------------------------------------*/
extern SPI_HandleTypeDef hspi3;
/* Private defines -----------------------------------------------------------*/
/* Private macros ------------------------------------------------------------*/
/* Macros defined for SPI communication */
#define VL53L8CX_COMMS_CHUNK_SIZE 4096
#define SPI_WRITE_MASK(x) (uint16_t)(x | 0x8000)  /* 1*/
#define SPI_READ_MASK(x)  (uint16_t)(x & ~0x8000) /* 0*/
/* Private variables ---------------------------------------------------------*/
/* Private function prototypes -----------------------------------------------*/
static void vl53l8cx_delay_ms(uint32_t time_ms)
{
  if (osKernelGetState() == osKernelRunning)
  {
    (void)osDelay(time_ms);
  }
  else
  {
    HAL_Delay(time_ms);
  }
}
/* Functions Definition ------------------------------------------------------*/
/**
* @brief  RdByte: Reads a single byte from a given register address.
* @param  p_platform: Platform-specific context or handle.
* @param  RegisterAdress: The address of the register to read from.
* @param  p_value: Pointer to a variable where the read byte will be stored.
* @retval uint8_t: Status of the read operation.
*/
uint8_t VL53L8CX_RdByte(VL53L8CX_Platform *p_platform,
                        uint16_t RegisterAdress,
                        uint8_t *p_value)
{
  return VL53L8CX_RdMulti(p_platform, RegisterAdress, p_value, 1);
}
/**
* @brief  WrByte: Writes a single byte to a given register address.
* @param  p_platform: Platform-specific context or handle.
* @param  RegisterAdress: The address of the register to write to.
* @param  value: The byte value to write.
* @retval uint8_t: Status of the write operation.
*/
uint8_t VL53L8CX_WrByte(VL53L8CX_Platform *p_platform,
                        uint16_t RegisterAdress,
                        uint8_t value)
{
  return VL53L8CX_WrMulti(p_platform, RegisterAdress, &value, 1);
}
/**
* @brief  VL53L8CX_WrMulti: Writes multiple bytes to consecutive registers starting at a given address.
* @param  p_platform: Platform-specific context or handle.
* @param  RegisterAdress: The starting address of the registers to write to.
* @param  p_values: Pointer to an array of bytes to write.
* @param  size: Number of bytes to write.
* @retval uint8_t: Status of the write operation.
*/
uint8_t VL53L8CX_WrMulti(VL53L8CX_Platform *p_platform,
                         uint16_t RegisterAdress,
                         uint8_t *p_values,
                         uint32_t size)
{
  uint8_t status = 0;
  uint32_t position = 0;
  uint32_t data_size = 0;
  uint16_t    temp;
  uint8_t *data_write;

  if ((p_platform == NULL) || (p_values == NULL))
  {
    return 1;
  }

  data_write = p_platform->spi_comm_buffer;

  for (position = 0; position < size; position += VL53L8CX_COMMS_CHUNK_SIZE)
  {
    if (size > VL53L8CX_COMMS_CHUNK_SIZE)
    {
      if ((position + VL53L8CX_COMMS_CHUNK_SIZE) > size)
      {
        data_size = size - position;
      }
      else
      {
        data_size = VL53L8CX_COMMS_CHUNK_SIZE;
      }
    }
    else
    {
      data_size = size;
    }

    temp = RegisterAdress+position;

    data_write[0] = SPI_WRITE_MASK(temp) >> 8;
    data_write[1] = SPI_WRITE_MASK(temp) & 0xFF;

    memcpy(&data_write[2], &p_values[position], data_size);

    data_size += 2;

    HAL_GPIO_WritePin(PA15_IMG_TOF_SPI3_NSS_GPIO_Port, PA15_IMG_TOF_SPI3_NSS_Pin, GPIO_PIN_RESET);
    status |= HAL_SPI_Transmit(&hspi3, data_write, (uint16_t)data_size, 100*data_size);
    HAL_GPIO_WritePin(PA15_IMG_TOF_SPI3_NSS_GPIO_Port, PA15_IMG_TOF_SPI3_NSS_Pin, GPIO_PIN_SET);
  }
  return status;
}
/**
* @brief  VL53L8CX_RdMulti: Reads multiple bytes from consecutive registers starting at a given address.
* @param  p_platform: Platform-specific context or handle.
* @param  RegisterAdress: The starting address of the registers to read from.
* @param  p_values: Pointer to an array where the read bytes will be stored.
* @param  size: Number of bytes to read.
* @retval uint8_t: Status of the read operation.
*/
uint8_t VL53L8CX_RdMulti(VL53L8CX_Platform *p_platform,
                         uint16_t RegisterAdress,
                         uint8_t *p_values,
                         uint32_t size)
{
  uint8_t status = 0;
  uint32_t position = 0;
  uint32_t data_size = 0;
  uint16_t    temp;
  uint8_t *tx_buf;
  uint8_t *rx_buf;

  if ((p_platform == NULL) || (p_values == NULL))
  {
    return 1;
  }

  tx_buf = &p_platform->spi_comm_buffer[0];
  rx_buf = &p_platform->spi_comm_buffer[VL53L8CX_COMMS_CHUNK_SIZE + 2];

  for (position = 0; position < size; position += VL53L8CX_COMMS_CHUNK_SIZE)
  {
    if (size > VL53L8CX_COMMS_CHUNK_SIZE)
    {
      if ((position + VL53L8CX_COMMS_CHUNK_SIZE) > size)
      {
        data_size = size - position;
      }
      else
      {
        data_size = VL53L8CX_COMMS_CHUNK_SIZE;
      }
    }
    else
    {
      data_size = size;
    }

    temp = RegisterAdress+position;

    tx_buf[0] = SPI_READ_MASK(temp) >> 8;
    tx_buf[1] = SPI_READ_MASK(temp) & 0xFF;
    memset(&tx_buf[2], 0x00, data_size);

    {
      int32_t lock = -1;
      if (osKernelGetState() == osKernelRunning)
      {
        lock = osKernelLock();
      }
      HAL_GPIO_WritePin(PA15_IMG_TOF_SPI3_NSS_GPIO_Port, PA15_IMG_TOF_SPI3_NSS_Pin, GPIO_PIN_RESET);
      status |= HAL_SPI_TransmitReceive(&hspi3, tx_buf, rx_buf, (uint16_t)(data_size + 2u), 2000u);
      HAL_GPIO_WritePin(PA15_IMG_TOF_SPI3_NSS_GPIO_Port, PA15_IMG_TOF_SPI3_NSS_Pin, GPIO_PIN_SET);
      if (lock >= 0)
      {
        (void)osKernelRestoreLock(lock);
      }
    }

    memcpy(p_values + position, &rx_buf[2], data_size);
  }
  return status;
}
/**
* @brief  VL53L8CX_Reset_Sensor: Resets the VL53L8CX sensor.
* @param  p_platform: Platform-specific context or handle.
* @retval uint8_t: Status of the reset operation.
*/
uint8_t VL53L8CX_Reset_Sensor(VL53L8CX_Platform *p_platform)
{
  (void)p_platform;
  HAL_GPIO_WritePin(PA15_IMG_TOF_SPI3_NSS_GPIO_Port, PA15_IMG_TOF_SPI3_NSS_Pin, GPIO_PIN_SET);

  /*
   * Configurazione robusta SPI3 su STM32H7 + FreeRTOS per VL53L8CX:
   * - Prescaler 4 -> 8 MHz / 4 = 2.0 MHz (entro il massimo 3.0 MHz da datasheet)
   * - MasterKeepIOState ENABLE -> mantiene SCK idle HIGH (Mode 3) senza glitch
   * - MasterReceiverAutoSusp ENABLE -> evita RX FIFO overrun sotto preemption FreeRTOS
   */
  hspi3.Init.BaudRatePrescaler      = SPI_BAUDRATEPRESCALER_4;
  hspi3.Init.NSSPMode               = SPI_NSS_PULSE_DISABLE;
  hspi3.Init.MasterReceiverAutoSusp = SPI_MASTER_RX_AUTOSUSP_ENABLE;
  hspi3.Init.MasterKeepIOState      = SPI_MASTER_KEEP_IO_STATE_ENABLE;
  (void)HAL_SPI_Init(&hspi3);

  /* Toggle EVK PWR EN pin */
  HAL_GPIO_WritePin(PB9_IMG_BRD_GPIO_PWR_EN_GPIO_Port, PB9_IMG_BRD_GPIO_PWR_EN_Pin, GPIO_PIN_RESET);
  vl53l8cx_delay_ms(DELAY_MS_100);
  HAL_GPIO_WritePin(PB9_IMG_BRD_GPIO_PWR_EN_GPIO_Port, PB9_IMG_BRD_GPIO_PWR_EN_Pin, GPIO_PIN_SET);
  vl53l8cx_delay_ms(DELAY_MS_100);
  return 0;
}
/**
* @brief  VL53L8CX_SwapBuffer: Swaps the endianness of a buffer in place.
* @param  buffer: Pointer to the buffer to swap.
* @param  size: Size of the buffer in bytes.
* @retval void
*/
void VL53L8CX_SwapBuffer(uint8_t *buffer,
                         uint16_t   size)
{
  uint32_t index_t, tmp;
  /* Example of possible implementation using <string.h> */
  for(index_t = 0; index_t < size; index_t = index_t + 4)
  {
    tmp = (
           buffer[index_t]<<24)
      |(buffer[index_t+1]<<16)
        |(buffer[index_t+2]<<8)
          |(buffer[index_t+3]);

    memcpy(&(buffer[index_t]), &tmp, 4);
  }
}
/**
* @brief  VL53L8CX_WaitMs: Delays the execution for a specified amount of milliseconds.
* @param  p_platform: Platform-specific context or handle.
* @param  TimeMs: The number of milliseconds to delay.
* @retval uint8_t: Status of the delay operation.
*/
uint8_t VL53L8CX_WaitMs(VL53L8CX_Platform *p_platform,
                        uint32_t TimeMs)
{
  (void)p_platform;
  vl53l8cx_delay_ms(TimeMs);
  return 0;
}
