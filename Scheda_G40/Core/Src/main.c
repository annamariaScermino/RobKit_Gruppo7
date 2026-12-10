/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Controllo PI di velocità (2 motori) via Sabertooth 2x12
  *                   in modalità Simplified Serial – STM32G4
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "usart.h"
#include "tim.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <stdio.h>
#include <math.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* ---- Periferiche (adatta ai nomi generati da CubeMX) --------------------- */
#define SABER_UART      hlpuart1   /* UART collegata a S1 della Sabertooth      */
#define LOG_UART        huart2     /* UART per la telemetria (PuTTY)            */
                                   /* NB: NON devono essere la stessa UART!     */
#define HTIM_ENC_SX     htim3      /* encoder motore sinistro                   */
#define HTIM_ENC_DX     htim4      /* encoder motore destro                     */

/* ---- Mappatura motori Sabertooth ---------------------------------------- */
#define SABER_MOTOR_SX  1          /* M1A/M1B */
#define SABER_MOTOR_DX  2          /* M2A/M2B */

/* ---- Abilitazione motori (1 = attivo, 0 = disabilitato) ---------------- */
#define USE_MOTOR_SX    1
#define USE_MOTOR_DX    1

/* Verso encoder: metti -1 se, con comando positivo, l'encoder conta all'indietro */
#define ENC_SIGN_SX     (-1)
#define ENC_SIGN_DX     (+1)

/* 1 = prova a gradino in anello aperto (identificazione), 0 = anello chiuso PI */
#define TEST_OPEN_LOOP  0
#define OL_STEP_PCT     30.0f      /* ampiezza gradino per l'identificazione    */

#define TEST_DURATION_MS 3000U
#define TS_MS            10U

/* ---- Sincronizzazione sinistro/destro (accoppiamento incrociato) ------- */
/* 1 = i riferimenti dei due motori vengono corretti in base alla differenza
 *     di posizione cumulativa, 0 = stesso riferimento REF per entrambi      */
#define USE_SYNC        1
/* Guadagno di sincronizzazione [impulsi/Ts per impulso di differenza].
 * diff = pos_sx - pos_dx: la correzione K_SYNC*diff viene tolta al sinistro
 * e aggiunta al destro, quindi la differenza si richiude con costante di
 * tempo ~ 1/(2*K_SYNC) campioni = 10 Ts = 100 ms, piu' lenta dell'anello
 * di velocita' (~60 ms) ma abbastanza rapida da non accumulare ritardo.
 * Con REF = 7.5 imp/Ts, 20 impulsi di differenza (~7 gradi di ruota con
 * 1056 imp/giro) correggono di 1 imp/Ts, cioe' ~13% del riferimento.      */
#define K_SYNC          0.05f
/* Correzione massima, in frazione del riferimento (0.30 = +/-30%)          */
#define SYNC_MAX_FRAC   0.30f

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */
static void Sabertooth_SendByte(uint8_t cmd);
static void Sabertooth_SetMotor(uint8_t motor, float u_pct);
static void Sabertooth_StopAll(void);
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
static void Sabertooth_SendByte(uint8_t cmd)
{
  HAL_UART_Transmit(&SABER_UART, &cmd, 1, 5);
}

/**
 * @brief  Comanda un motore in Simplified Serial.
 * @param  motor  1 o 2
 * @param  u_pct  -100 (indietro max) .. 0 (stop) .. +100 (avanti max)
 *         M1: 1..64..127   M2: 128..192..255  (63 passi per verso)
 */
static void Sabertooth_SetMotor(uint8_t motor, float u_pct)
{
  if (u_pct >  100.0f) u_pct =  100.0f;
  if (u_pct < -100.0f) u_pct = -100.0f;

  int16_t step = (int16_t)lroundf(u_pct * 63.0f / 100.0f);   /* -63..+63 */
  uint8_t cmd  = (motor == 1) ? (uint8_t)(64 + step)
                              : (uint8_t)(192 + step);
  Sabertooth_SendByte(cmd);
}

/** Byte 0 = arresto di entrambi i motori */
static void Sabertooth_StopAll(void)
{
  Sabertooth_SendByte(0);
}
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
  MX_LPUART1_UART_Init();
  MX_TIM3_Init();
  MX_TIM4_Init();
  MX_USART2_UART_Init();
  /* USER CODE BEGIN 2 */
  HAL_Delay(2000);                       /* avvio Sabertooth */
  Sabertooth_StopAll();

  HAL_TIM_Encoder_Start(&HTIM_ENC_SX, TIM_CHANNEL_ALL);
  HAL_TIM_Encoder_Start(&HTIM_ENC_DX, TIM_CHANNEL_ALL);

  HAL_Delay(3000);                       /* tempo per aprire il log su PuTTY */

  /* Riferimento: 750 impulsi/s = 7.5 impulsi ogni 10 ms */
  const float REF_CPS      = 750.0f;
  const float TS_SEC       = TS_MS / 1000.0f;
  const float REF_CNT_TS   = REF_CPS * TS_SEC;

  /* !!! Guadagni ereditati dalla G0: DA RIDENTIFICARE con la Sabertooth !!!
   * Anche il feedforward di zona morta (FF_SX/FF_DX) va riverificato con la
   * Sabertooth: le percentuali di spunto della G0 non valgono per forza qui. */
  const float KP_SX = 12.61f, KI_SX = 2.189f, FF_SX = 19.0f;
  const float KP_DX = 13.54f, KI_DX = 2.212f, FF_DX = 24.5f;

  float integ_sx = 0.0f, integ_dx = 0.0f;
  float u_sx = 0.0f, u_dx = 0.0f;

  /* Posizione cumulativa con segno [impulsi] (1 giro ruota = 1056 impulsi) */
  int32_t pos_sx = 0, pos_dx = 0;

  /* Riferimenti di velocita' dei due motori [impulsi / Ts] */
  float ref_sx = REF_CNT_TS, ref_dx = REF_CNT_TS;

  int16_t prev_cnt_sx = (int16_t)__HAL_TIM_GET_COUNTER(&HTIM_ENC_SX);
  int16_t prev_cnt_dx = (int16_t)__HAL_TIM_GET_COUNTER(&HTIM_ENC_DX);

  uint32_t t_start = HAL_GetTick();
  uint32_t t_prev  = t_start;

#if TEST_OPEN_LOOP
  printf("START_OPEN_LOOP\r\n");
#else
  printf("START_CLOSED_LOOP\r\n");
#endif
  printf("t_ms,ref_cps,vel_sx_cps,vel_dx_cps,u_sx_pct,u_dx_pct,"
         "pos_sx,pos_dx,ref_sx_cps,ref_dx_cps\r\n");

  while ((HAL_GetTick() - t_start) < TEST_DURATION_MS)
  {
    uint32_t now = HAL_GetTick();
    if ((now - t_prev) < TS_MS) continue;
    t_prev = now;

    /* 1. Incremento encoder con segno (wrap-around 16 bit) */
    int16_t cnt_sx = (int16_t)__HAL_TIM_GET_COUNTER(&HTIM_ENC_SX);
    int16_t cnt_dx = (int16_t)__HAL_TIM_GET_COUNTER(&HTIM_ENC_DX);
    float meas_sx = (float)(ENC_SIGN_SX * (int16_t)(cnt_sx - prev_cnt_sx));
    float meas_dx = (float)(ENC_SIGN_DX * (int16_t)(cnt_dx - prev_cnt_dx));
    prev_cnt_sx = cnt_sx;
    prev_cnt_dx = cnt_dx;

    /* Posizione cumulativa: somma degli incrementi con segno */
    pos_sx += (int32_t)meas_sx;
    pos_dx += (int32_t)meas_dx;

#if TEST_OPEN_LOOP
    /* 2. Gradino in anello aperto per identificare il nuovo modello */
    u_sx = USE_MOTOR_SX ? OL_STEP_PCT : 0.0f;
    u_dx = USE_MOTOR_DX ? OL_STEP_PCT : 0.0f;
#else
    /* 2. Riferimenti con sincronizzazione incrociata.
     *    Se il destro resta indietro (diff > 0) il sinistro rallenta e il
     *    destro accelera; viceversa se e' il sinistro a restare indietro. */
#if USE_SYNC
    float diff = (float)(pos_sx - pos_dx);
    float corr = K_SYNC * diff;
    float corr_max = SYNC_MAX_FRAC * fabsf(REF_CNT_TS);
    if      (corr >  corr_max) corr =  corr_max;
    else if (corr < -corr_max) corr = -corr_max;
    ref_sx = REF_CNT_TS - corr;
    ref_dx = REF_CNT_TS + corr;

    /* Anti-windup tra i motori (marcia avanti). Di norma basta la
     * correzione qui sopra: se il motore indietro e' saturo la differenza
     * cresce finche' l'altro scende alla sua velocita'. Se pero' la
     * correzione e' gia' al limite (+/-30%) e il motore indietro e' saturo
     * (u del passo precedente al 100%), l'altro non deve comunque superare
     * la velocita' reale del saturo. Il limite agisce solo a correzione
     * piena, quindi non interviene all'avvio quando i due sono allineati. */
    if (corr >=  corr_max && u_dx >= 100.0f && ref_sx > meas_dx)
      ref_sx = (meas_dx > 0.0f) ? meas_dx : 0.0f;
    if (corr <= -corr_max && u_sx >= 100.0f && ref_dx > meas_sx)
      ref_dx = (meas_sx > 0.0f) ? meas_sx : 0.0f;
#else
    ref_sx = REF_CNT_TS;
    ref_dx = REF_CNT_TS;
#endif

    /* Errore [impulsi / Ts] */
    float err_sx = ref_sx - meas_sx;
    float err_dx = ref_dx - meas_dx;

    /* 3. PI + feedforward zona morta (con segno del riferimento)
     *    + anti-windup a integrazione condizionata */
    float ff_sx = (ref_sx > 0.0f) ? FF_SX : (ref_sx < 0.0f ? -FF_SX : 0.0f);
    float ff_dx = (ref_dx > 0.0f) ? FF_DX : (ref_dx < 0.0f ? -FF_DX : 0.0f);

#if USE_MOTOR_SX
    float cand_sx = integ_sx + KI_SX * err_sx;
    u_sx = ff_sx + KP_SX * err_sx + cand_sx;
    if      (u_sx >  100.0f) u_sx =  100.0f;
    else if (u_sx < -100.0f) u_sx = -100.0f;
    else                     integ_sx = cand_sx;
#else
    u_sx = 0.0f;
#endif

#if USE_MOTOR_DX
    float cand_dx = integ_dx + KI_DX * err_dx;
    u_dx = ff_dx + KP_DX * err_dx + cand_dx;
    if      (u_dx >  100.0f) u_dx =  100.0f;
    else if (u_dx < -100.0f) u_dx = -100.0f;
    else                     integ_dx = cand_dx;
#else
    u_dx = 0.0f;
#endif
#endif

    /* 4. Attuazione: 1 byte per motore alla Sabertooth */
#if USE_MOTOR_SX
    Sabertooth_SetMotor(SABER_MOTOR_SX, u_sx);
#endif
#if USE_MOTOR_DX
    Sabertooth_SetMotor(SABER_MOTOR_DX, u_dx);
#endif

    /* 5. Telemetria CSV */
    printf("%lu,%.0f,%.1f,%.1f,%.1f,%.1f,%ld,%ld,%.1f,%.1f\r\n",
           now, REF_CPS, meas_sx / TS_SEC, meas_dx / TS_SEC, u_sx, u_dx,
           (long)pos_sx, (long)pos_dx, ref_sx / TS_SEC, ref_dx / TS_SEC);
  }

  /* Arresto sicuro */
  Sabertooth_StopAll();
  printf("END_TEST\r\n");
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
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
/* Redirezione printf sulla UART di telemetria (GCC / STM32CubeIDE) */
int __io_putchar(int ch)
{
  HAL_UART_Transmit(&LOG_UART, (uint8_t *)&ch, 1, HAL_MAX_DELAY);
  return ch;
}
/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* In Simplified Serial la Sabertooth mantiene l'ultimo comando:
     prova a fermare i motori prima di bloccarti */
  uint8_t stop = 0;
  HAL_UART_Transmit(&SABER_UART, &stop, 1, 5);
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
