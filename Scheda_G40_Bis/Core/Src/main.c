/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Identificazione Open-Loop motore CC (Guida 2v2, sez. 2.3-2.4)
  *                   Gradini PWM: 20%, 40%, 50%, 60%, 80%, 100% con pausa a 0%
  *                   e acquisizione velocita' angolare ruote [rad/s] ogni 10 ms.
  ******************************************************************************
  */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "tim.h"
#include "usart.h"
#include "gpio.h"
#include "sabertooth.h"

/* Private define ------------------------------------------------------------*/
#define TS_MS               10U             /* Periodo di campionamento: 10 ms (100 Hz) */
#define TS_SEC              0.01f           /* Passo di campionamento [s] */
#define TWO_PI_F            6.28318530718f  /* 2 * pi */

/* Risoluzione encoder x4 misurata sul rover [tick/giro ruota] */
#define TICKS_PER_REV_SX    1167.0f         /* Motore Sinistro (TIM3) */
#define TICKS_PER_REV_DX    1120.0f         /* Motore Destro (TIM4) */

/* Limite sicurezza duty cycle Sabertooth [%] (~7 V medi su batteria 11.1 V).
 * Il comando logico pwm_cmd_pct in [0..100%] viene scalato linearmente in [0..MAX_PWM_PCT].
 * Se si alimenta da banco a 6 V, impostare MAX_PWM_PCT a 100.0f. */
#define MAX_PWM_PCT         63.0f

/* Filtro EMA solo per le variabili ausiliarie filtrate (per tau usare omega_*_rads grezza) */
#define VEL_FILTER_ALPHA    0.25f

/* Temporizzazione sequenza open-loop a gradini */
#define REST_DURATION_MS    2000U           /* Pausa a 0% prima di ogni gradino [ms] */
#define STEP_DURATION_MS    3000U           /* Durata di ciascun gradino [ms] */

/* Sequenza gradini PWM logici [%] */
static const float STEP_LEVELS_PCT[] = { 20.0f, 40.0f, 50.0f, 60.0f, 80.0f, 100.0f };
#define NUM_STEPS           ((uint8_t)(sizeof(STEP_LEVELS_PCT) / sizeof(STEP_LEVELS_PCT[0])))

/* Private variables ---------------------------------------------------------*/
/* Variabili globali volatile per acquisizione/controllo in STM32CubeMonitor */
volatile float   pwm_cmd_pct        = 0.0f; /* Riferimento PWM logico U0 [0..100 %] */
volatile float   pwm_sabertooth_pct = 0.0f; /* Duty effettivo inviato al Sabertooth [%] */
volatile uint8_t current_step_idx   = 0u;   /* Indice gradino attivo (0..5) */
volatile uint8_t in_step            = 0u;   /* 0 = pausa a 0%, 1 = gradino attivo */

/* Controlli opzionali da CubeMonitor / Live Watch */
volatile uint8_t test_enable        = 1u;   /* 1 = test attivo, 0 = stop immediato */
volatile uint8_t manual_mode        = 0u;   /* 0 = loop automatico, 1 = usa manual_pwm_pct */
volatile float   manual_pwm_pct     = 0.0f; /* Comando PWM manuale [-100..100 %] */

/* Misure encoder e velocita' angolare */
volatile int16_t delta_sx           = 0;    /* Delta tick SX in TS_MS */
volatile int16_t delta_dx           = 0;    /* Delta tick DX in TS_MS */
volatile float   omega_sx_rads      = 0.0f; /* Velocita' angolare grezza SX [rad/s] */
volatile float   omega_dx_rads      = 0.0f; /* Velocita' angolare grezza DX [rad/s] */
volatile float   omega_sx_filt_rads = 0.0f; /* Velocita' angolare filtrata EMA SX [rad/s] */
volatile float   omega_dx_filt_rads = 0.0f; /* Velocita' angolare filtrata EMA DX [rad/s] */
volatile float   vel_sx_imp_s       = 0.0f; /* Velocita' grezza SX [impulsi/s] */
volatile float   vel_dx_imp_s       = 0.0f; /* Velocita' grezza DX [impulsi/s] */

/* Stato interno encoder e sequenza */
static uint16_t prev_cnt_sx    = 0u;
static uint16_t prev_cnt_dx    = 0u;
static uint8_t  seq_started    = 0u;
static uint8_t  step_idx       = 0u;
static uint32_t phase_start_ms = 0u;

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static int16_t Get_Encoder_Delta(TIM_TypeDef *TIMx, uint16_t *prev_cnt);
static float ClampFloat(float val, float min_val, float max_val);

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{
  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* Configure the system clock */
  SystemClock_Config();

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_LPUART1_UART_Init();
  MX_TIM3_Init();
  MX_TIM4_Init();

  /* Avvio encoder in quadratura (Encoder Mode 3) su TIM3 (SX) e TIM4 (DX) */
  HAL_TIM_Encoder_Start(&htim3, TIM_CHANNEL_ALL);
  HAL_TIM_Encoder_Start(&htim4, TIM_CHANNEL_ALL);

  prev_cnt_sx = (uint16_t)TIM3->CNT;
  prev_cnt_dx = (uint16_t)TIM4->CNT;

  /* Avvio non bloccante Sabertooth 2x12 in Packetized Serial (autobaud + timeout) */
  Sabertooth_Init();

  uint32_t last_tick = HAL_GetTick();

  /* Infinite loop */
  while (1)
  {
    uint32_t now = HAL_GetTick();
    if ((now - last_tick) >= TS_MS)
    {
      last_tick += TS_MS;

      /* 1. Acquisizione delta tick encoder con gestione automatica overflow 16-bit */
      int16_t d_sx = Get_Encoder_Delta(TIM3, &prev_cnt_sx);
      int16_t d_dx = Get_Encoder_Delta(TIM4, &prev_cnt_dx);
      delta_sx = d_sx;
      delta_dx = d_dx;

      /* 2. Calcolo velocita' in impulsi/s e velocita' angolare ruote in rad/s */
      float v_sx_imp = (float)d_sx / TS_SEC;
      float v_dx_imp = (float)d_dx / TS_SEC;
      vel_sx_imp_s = v_sx_imp;
      vel_dx_imp_s = v_dx_imp;

      float w_sx = (v_sx_imp / TICKS_PER_REV_SX) * TWO_PI_F;
      float w_dx = (v_dx_imp / TICKS_PER_REV_DX) * TWO_PI_F;
      omega_sx_rads = w_sx;
      omega_dx_rads = w_dx;

      omega_sx_filt_rads = (VEL_FILTER_ALPHA * w_sx) + ((1.0f - VEL_FILTER_ALPHA) * omega_sx_filt_rads);
      omega_dx_filt_rads = (VEL_FILTER_ALPHA * w_dx) + ((1.0f - VEL_FILTER_ALPHA) * omega_dx_filt_rads);

      /* 3. Generazione gradino PWM open-loop (attende fine autobaud Sabertooth) */
      if ((g_sabertooth_stats.ready == 0u) || (test_enable == 0u))
      {
        pwm_cmd_pct = 0.0f;
        in_step     = 0u;
        seq_started = 0u;
      }
      else if (manual_mode != 0u)
      {
        float cmd = ClampFloat(manual_pwm_pct, -100.0f, 100.0f);
        pwm_cmd_pct = cmd;
        in_step     = (cmd != 0.0f) ? 1u : 0u;
        seq_started = 0u;
      }
      else
      {
        if (seq_started == 0u)
        {
          seq_started      = 1u;
          step_idx         = 0u;
          current_step_idx = 0u;
          in_step          = 0u;
          phase_start_ms   = now;
          pwm_cmd_pct      = 0.0f;
        }
        else if (in_step == 0u)
        {
          /* Fase di riposo a 0% prima del gradino */
          pwm_cmd_pct = 0.0f;
          if ((now - phase_start_ms) >= REST_DURATION_MS)
          {
            in_step          = 1u;
            phase_start_ms   = now;
            current_step_idx = step_idx;
            pwm_cmd_pct      = STEP_LEVELS_PCT[step_idx];
          }
        }
        else
        {
          /* Fase di gradino attivo */
          pwm_cmd_pct = STEP_LEVELS_PCT[step_idx];
          if ((now - phase_start_ms) >= STEP_DURATION_MS)
          {
            in_step          = 0u;
            phase_start_ms   = now;
            step_idx         = (uint8_t)((step_idx + 1u) % NUM_STEPS);
            current_step_idx = step_idx;
            pwm_cmd_pct      = 0.0f;
          }
        }
      }

      /* 4. Scalatura di sicurezza su batteria 11.1 V e invio al Sabertooth 2x12 */
      float duty = ClampFloat(pwm_cmd_pct, -100.0f, 100.0f) * (MAX_PWM_PCT / 100.0f);
      duty = ClampFloat(duty, -MAX_PWM_PCT, MAX_PWM_PCT);
      pwm_sabertooth_pct = duty;

      Sabertooth_Drive(duty, duty);
    }
  }
}

/**
  * @brief  Calcola il delta tick a 16-bit gestendo automaticamente overflow/underflow
  *         (Guida 2v2, sez. 5.2, Listing 1).
  */
static int16_t Get_Encoder_Delta(TIM_TypeDef *TIMx, uint16_t *prev_cnt)
{
  uint16_t current_cnt = (uint16_t)TIMx->CNT;
  int16_t delta = (int16_t)(current_cnt - *prev_cnt);
  *prev_cnt = current_cnt;
  return delta;
}

static float ClampFloat(float val, float min_val, float max_val)
{
  if (val > max_val)
  {
    return max_val;
  }
  if (val < min_val)
  {
    return min_val;
  }
  return val;
}

/**
  * @brief System Clock Configuration (HSI 16 MHz)
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  HAL_PWREx_ControlVoltageScaling(PWR_REGULATOR_VOLTAGE_SCALE1);

  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_NONE;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK
                              | RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_HSI;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_0) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief  This function is executed in case of error condition.
  * @retval None
  */
void Error_Handler(void)
{
  Sabertooth_StopAll();
  __disable_irq();
  while (1)
  {
  }
}
