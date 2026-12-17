/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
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
#include "main.h"
#include "adc.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

#define DEADZONE 40
#define MAX_OUT  100

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */
volatile uint8_t channel_index = 0;


typedef struct {
    volatile uint16_t raw_adc; // Puntatore alla variabile aggiornata dall'ADC
    uint16_t center;            // Valore di zero calibrato all'avvio
    int16_t  value;             // Valore elaborato (-100 .. +100)
} JoystickAxis_t;

JoystickAxis_t axis_steering;
JoystickAxis_t axis_speed;

volatile int16_t vel = 0;
volatile int16_t sterzo = 0;


/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
void Axis_Calibrate(JoystickAxis_t *axis);
int16_t Axis_Read(JoystickAxis_t *axis);
int16_t Joystick_GetSteering(void);
int16_t Joystick_GetSpeed(void);
void Joystick_UpdateAll(int16_t *out_speed, int16_t *out_steering);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */



/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_ADC1_Init();
  /* USER CODE BEGIN 2 */

  HAL_ADCEx_Calibration_Start(&hadc1, ADC_SINGLE_ENDED);
  HAL_ADC_Start_IT(&hadc1);

  Axis_Calibrate(&axis_steering);
  Axis_Calibrate(&axis_speed);


  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
	  vel    = Joystick_GetSpeed();
	  sterzo = Joystick_GetSteering();

	  HAL_Delay(20);

  }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Configure the main internal regulator output voltage
  */
  HAL_PWREx_ControlVoltageScaling(PWR_REGULATOR_VOLTAGE_SCALE1);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_NONE;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_HSI;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_0) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */

// Calibra lo zero di un singolo asse
void Axis_Calibrate(JoystickAxis_t *axis)
{
    uint32_t sum = 0;
    HAL_Delay(50);

    for (int i = 0; i < 32; i++) {
        sum += axis->raw_adc;
        HAL_Delay(2);
    }
    axis->center = sum / 32;
}

// Calcola e aggiorna il valore (-100 .. +100) di un singolo asse
int16_t Axis_Read(JoystickAxis_t *axis)
{
    int32_t delta = (int32_t)(axis->raw_adc) - (int32_t)(axis->center);

    // Deadzone
    if (delta > -DEADZONE && delta < DEADZONE) {
        axis->value = 0;
        return 0;
    }

    int32_t scaled = 0;
    if (delta > 0) {
        scaled = -((delta - DEADZONE) * MAX_OUT) / (4095 - axis->center - DEADZONE);
    } else {
        scaled = -((delta + DEADZONE) * MAX_OUT) / (axis->center - DEADZONE);
    }

    if (scaled > MAX_OUT)  scaled = MAX_OUT;
    if (scaled < -MAX_OUT) scaled = -MAX_OUT;

    axis->value = (int16_t)scaled;
    return axis->value;
}


// 1. Solo Sterzo (Asse X)
int16_t Joystick_GetSteering(void)
{
    return -Axis_Read(&axis_steering);
}

// 2. Solo Velocità (Asse Y)
int16_t Joystick_GetSpeed(void)
{
    return Axis_Read(&axis_speed);
}

// 3. Entrambi contemporaneamente
void Joystick_UpdateAll(int16_t *out_speed, int16_t *out_steering)
{
    *out_speed    = Joystick_GetSpeed();
    *out_steering = Joystick_GetSteering();
}


void HAL_ADC_ConvCpltCallback(ADC_HandleTypeDef* hadc)
{
	if(hadc->Instance == ADC1){
		if(!channel_index){
			axis_steering.raw_adc = HAL_ADC_GetValue(&hadc1);
			channel_index=1;
		}else{
			axis_speed.raw_adc = HAL_ADC_GetValue(&hadc1);
			channel_index=0;
		}

	}
}



/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}
#ifdef USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
