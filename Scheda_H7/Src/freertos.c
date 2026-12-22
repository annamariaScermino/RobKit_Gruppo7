/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * File Name          : freertos.c
  * Description        : Code for freertos applications
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
#include "FreeRTOS.h"
#include "task.h"
#include "main.h"
#include "FreeRTOS.h"
#include "cmsis_os2.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "tim.h"
#include "fsm_logic.h"
#include "robokit_navigation.h"
#include "robokit_sensors_test.h"
#include "robokit_tof_test.h"
#include <stdbool.h>
#include "custom_motion_sensors.h"
#include "vl53l8cx_api.h"

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
typedef struct
{
  CUSTOM_MOTION_SENSOR_Axes_t acc;
  CUSTOM_MOTION_SENSOR_Axes_t gyro;
  CUSTOM_MOTION_SENSOR_Axes_t mag;
} MOTION_SENSOR_DATA_t;

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
/* 1 = test accelerometro/giroscopio/magnetometro in Live Watch (g_h7_sensors), 0 = disattivo */
#ifndef SENSORS_HW_TEST
#define SENSORS_HW_TEST         1
#endif
#define SENSORS_TEST_PERIOD_MS  20u

/* 1 = test ToF VL53L8CX in Live Watch (g_h7_tof), 0 = disattivo */
#ifndef TOF_HW_TEST
#define TOF_HW_TEST             1
#endif
#define TOF_TEST_PERIOD_MS      5u

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
/* USER CODE BEGIN Variables */

/* USER CODE END Variables */
/* Definitions for OS_Task_Default */
osThreadId_t OS_Task_DefaultHandle;
const osThreadAttr_t OS_Task_Default_attributes = {
  .name = "OS_Task_Default",
  .stack_size = 128 * 4,
  .priority = (osPriority_t) osPriorityBelowNormal,
};
/* Definitions for OS_Task_UI */
osThreadId_t OS_Task_UIHandle;
const osThreadAttr_t OS_Task_UI_attributes = {
  .name = "OS_Task_UI",
  .stack_size = 1024 * 4,
  .priority = (osPriority_t) osPriorityAboveNormal,
};
/* Definitions for OS_Task_Snsr */
osThreadId_t OS_Task_SnsrHandle;
const osThreadAttr_t OS_Task_Snsr_attributes = {
  .name = "OS_Task_Snsr",
  .stack_size = 512 * 4,
  .priority = (osPriority_t) osPriorityNormal,
};
/* Definitions for OS_Task_Odomtry */
osThreadId_t OS_Task_OdomtryHandle;
const osThreadAttr_t OS_Task_Odomtry_attributes = {
  .name = "OS_Task_Odomtry",
  .stack_size = 512 * 4,
  .priority = (osPriority_t) osPriorityNormal,
};
/* Definitions for OS_Task_Camera */
osThreadId_t OS_Task_CameraHandle;
const osThreadAttr_t OS_Task_Camera_attributes = {
  .name = "OS_Task_Camera",
  .stack_size = 1024 * 4,
  .priority = (osPriority_t) osPriorityNormal,
};
/* Definitions for OS_Queue_Sensor_Data */
osMessageQueueId_t OS_Queue_Sensor_DataHandle;
const osMessageQueueAttr_t OS_Queue_Sensor_Data_attributes = {
  .name = "OS_Queue_Sensor_Data"
};
/* Definitions for Odometry_data_ready */
osSemaphoreId_t Odometry_data_readyHandle;
const osSemaphoreAttr_t Odometry_data_ready_attributes = {
  .name = "Odometry_data_ready"
};
/* Definitions for Camera_data_ready */
osSemaphoreId_t Camera_data_readyHandle;
const osSemaphoreAttr_t Camera_data_ready_attributes = {
  .name = "Camera_data_ready"
};

/* Private function prototypes -----------------------------------------------*/
/* USER CODE BEGIN FunctionPrototypes */
static void buzzer_startup_jingle(void);
/* USER CODE END FunctionPrototypes */

void OS_Task_Default_Start(void *argument);
void OS_Task_Start_UI(void *argument);
void OS_Task_Snsr_Start(void *argument);
void OS_Task_Odomtry_Start(void *argument);
void OS_Task_Camera_Start(void *argument);

void MX_FREERTOS_Init(void); /* (MISRA C 2004 rule 8.1) */

/* Hook prototypes */
void vApplicationIdleHook(void);
void vApplicationTickHook(void);
void vApplicationStackOverflowHook(xTaskHandle xTask, char *pcTaskName);
void vApplicationMallocFailedHook(void);

/* USER CODE BEGIN 2 */
void vApplicationIdleHook( void )
{
   /* vApplicationIdleHook() will only be called if configUSE_IDLE_HOOK is set
   to 1 in FreeRTOSConfig.h. It will be called on each iteration of the idle
   task. It is essential that code added to this hook function never attempts
   to block in any way (for example, call xQueueReceive() with a block time
   specified, or call vTaskDelay()). If the application makes use of the
   vTaskDelete() API function (as this demo application does) then it is also
   important that vApplicationIdleHook() is permitted to return to its calling
   function, because it is the responsibility of the idle task to clean up
   memory allocated by the kernel to any task that has since been deleted. */
}
/* USER CODE END 2 */

/* USER CODE BEGIN 3 */
void vApplicationTickHook( void )
{
   /* This function will be called by each tick interrupt if
   configUSE_TICK_HOOK is set to 1 in FreeRTOSConfig.h. User code can be
   added here, but the tick hook is called from an interrupt context, so
   code must not attempt to block, and only the interrupt safe FreeRTOS API
   functions can be used (those that end in FromISR()). */
}
/* USER CODE END 3 */

/* USER CODE BEGIN 4 */
void vApplicationStackOverflowHook(xTaskHandle xTask, char *pcTaskName)
{
   /* Run time stack overflow checking is performed if
   configCHECK_FOR_STACK_OVERFLOW is defined to 1 or 2. This hook function is
   called if a stack overflow is detected. */
}
/* USER CODE END 4 */

/* USER CODE BEGIN 5 */
void vApplicationMallocFailedHook(void)
{
   /* vApplicationMallocFailedHook() will only be called if
   configUSE_MALLOC_FAILED_HOOK is set to 1 in FreeRTOSConfig.h. It is a hook
   function that will get called if a call to pvPortMalloc() fails.
   pvPortMalloc() is called internally by the kernel whenever a task, queue,
   timer or semaphore is created. It is also called by various parts of the
   demo application. If heap_1.c or heap_2.c are used, then the size of the
   heap available to pvPortMalloc() is defined by configTOTAL_HEAP_SIZE in
   FreeRTOSConfig.h, and the xPortGetFreeHeapSize() API function can be used
   to query the size of free heap space that remains (although it does not
   provide information on how the remaining heap might be fragmented). */
}
/* USER CODE END 5 */

/**
  * @brief  FreeRTOS initialization
  * @param  None
  * @retval None
  */
void MX_FREERTOS_Init(void) {
  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* USER CODE BEGIN RTOS_MUTEX */
  /* add mutexes, ... */
  /* USER CODE END RTOS_MUTEX */

  /* Create the semaphores(s) */
  /* creation of Odometry_data_ready */
  Odometry_data_readyHandle = osSemaphoreNew(1, 1, &Odometry_data_ready_attributes);

  /* creation of Camera_data_ready */
  Camera_data_readyHandle = osSemaphoreNew(1, 1, &Camera_data_ready_attributes);

  /* USER CODE BEGIN RTOS_SEMAPHORES */
  /* add semaphores, ... */
  /* USER CODE END RTOS_SEMAPHORES */

  /* USER CODE BEGIN RTOS_TIMERS */
  /* start timers, add new ones, ... */
  /* USER CODE END RTOS_TIMERS */

  /* Create the queue(s) */
  /* creation of OS_Queue_Sensor_Data */
  OS_Queue_Sensor_DataHandle = osMessageQueueNew (64, sizeof(MOTION_SENSOR_DATA_t), &OS_Queue_Sensor_Data_attributes);

  /* USER CODE BEGIN RTOS_QUEUES */
  /* add queues, ... */
  /* USER CODE END RTOS_QUEUES */

  /* Create the thread(s) */
  /* creation of OS_Task_Default */
  OS_Task_DefaultHandle = osThreadNew(OS_Task_Default_Start, NULL, &OS_Task_Default_attributes);

  /* creation of OS_Task_UI */
  OS_Task_UIHandle = osThreadNew(OS_Task_Start_UI, NULL, &OS_Task_UI_attributes);

  /* creation of OS_Task_Snsr */
  OS_Task_SnsrHandle = osThreadNew(OS_Task_Snsr_Start, NULL, &OS_Task_Snsr_attributes);

  /* creation of OS_Task_Odomtry */
  OS_Task_OdomtryHandle = osThreadNew(OS_Task_Odomtry_Start, NULL, &OS_Task_Odomtry_attributes);

  /* creation of OS_Task_Camera */
  OS_Task_CameraHandle = osThreadNew(OS_Task_Camera_Start, NULL, &OS_Task_Camera_attributes);

  /* USER CODE BEGIN RTOS_THREADS */
  /* add threads, ... */
  /* USER CODE END RTOS_THREADS */

  /* USER CODE BEGIN RTOS_EVENTS */
  /* add events, ... */
  /* USER CODE END RTOS_EVENTS */

}

/* USER CODE BEGIN Header_OS_Task_Default_Start */
/**
  * @brief  Function implementing the OS_Task_Default thread.
  * @param  argument: Not used
  * @retval None
  */
/* USER CODE END Header_OS_Task_Default_Start */
void OS_Task_Default_Start(void *argument)
{
  /* USER CODE BEGIN OS_Task_Default_Start */
  fsm_logic_init();
  /* Infinite loop */
  for(;;)
  {
    fsm_logic();   /* comunicazione CAN, un passo ogni 1 ms */
    osDelay(1);
  }
  /* USER CODE END OS_Task_Default_Start */
}

/* USER CODE BEGIN Header_OS_Task_Start_UI */
/**
* @brief Function implementing the OS_Task_UI thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_OS_Task_Start_UI */
void OS_Task_Start_UI(void *argument)
{
  /* USER CODE BEGIN OS_Task_Start_UI */
  buzzer_startup_jingle();
  /* Infinite loop */
  for(;;)
  {
    osDelay(1);
  }
  /* USER CODE END OS_Task_Start_UI */
}

/* USER CODE BEGIN Header_OS_Task_Snsr_Start */
/**
* @brief Function implementing the OS_Task_Snsr thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_OS_Task_Snsr_Start */
void OS_Task_Snsr_Start(void *argument)
{
  /* USER CODE BEGIN OS_Task_Snsr_Start */
#if SENSORS_HW_TEST
  Robokit_SensorsTest_Init();
  /* Infinite loop */
  for(;;)
  {
    Robokit_SensorsTest_Step(HAL_GetTick());
    osDelay(SENSORS_TEST_PERIOD_MS);
  }
#else
  /* Infinite loop */
  for(;;)
  {
    osDelay(1);
  }
#endif
  /* USER CODE END OS_Task_Snsr_Start */
}

/* USER CODE BEGIN Header_OS_Task_Odomtry_Start */
/**
* @brief Function implementing the OS_Task_Odomtry thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_OS_Task_Odomtry_Start */
void OS_Task_Odomtry_Start(void *argument)
{
  /* USER CODE BEGIN OS_Task_Odomtry_Start */
  uint32_t tick;
  Robokit_Nav_Init(1000.0f / (float)NAV_PERIOD_MS);
  tick = osKernelGetTickCount();
  /* Infinite loop */
  for(;;)
  {
    Robokit_Nav_Step(HAL_GetTick());
    tick += NAV_PERIOD_MS;
    osDelayUntil(tick);
  }
  /* USER CODE END OS_Task_Odomtry_Start */
}

/* USER CODE BEGIN Header_OS_Task_Camera_Start */
/**
* @brief Function implementing the OS_Task_Camera thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_OS_Task_Camera_Start */
void OS_Task_Camera_Start(void *argument)
{
  /* USER CODE BEGIN OS_Task_Camera_Start */
#if TOF_HW_TEST
  Robokit_ToFTest_Init();
  /* Infinite loop */
  for(;;)
  {
    Robokit_ToFTest_Step(HAL_GetTick());
    osDelay(TOF_TEST_PERIOD_MS);
  }
#else
  /* Infinite loop */
  for(;;)
  {
    osDelay(1);
  }
#endif
  /* USER CODE END OS_Task_Camera_Start */
}

/* Private application code --------------------------------------------------*/
/* USER CODE BEGIN Application */
static void buzzer_play_tone(uint32_t freq_hz, uint32_t duration_ms)
{
  if (freq_hz > 0u)
  {
    uint32_t period = (1000000u / freq_hz) - 1u;
    __HAL_TIM_SET_AUTORELOAD(&htim24, period);
    __HAL_TIM_SET_COMPARE(&htim24, TIM_CHANNEL_2, (period + 1u) / 2u);
    __HAL_TIM_SET_COUNTER(&htim24, 0u);
    (void)HAL_TIM_PWM_Start(&htim24, TIM_CHANNEL_2);
  }
  osDelay(duration_ms);
  __HAL_TIM_SET_COMPARE(&htim24, TIM_CHANNEL_2, 0u);
  (void)HAL_TIM_PWM_Stop(&htim24, TIM_CHANNEL_2);
}

static void buzzer_startup_jingle(void)
{
  buzzer_play_tone(2000u, 90u);
  osDelay(25u);
  buzzer_play_tone(2600u, 90u);
  osDelay(25u);
  buzzer_play_tone(3900u, 150u);
}
/* USER CODE END Application */

