/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body - Closed-loop PI motor control (G4 + 2x12)
  ******************************************************************************
  */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "fdcan.h"
#include "tim.h"
#include "usart.h"
#include "gpio.h"
#include "can_g40.h"
#include "sabertooth.h"
#if CAN_PAIR_TEST_MODE
#include <stdio.h>
#include <string.h>
#endif

/* Private define ------------------------------------------------------------*/
#define TS_SEC          0.01f       /* Periodo di campionamento: 10 ms */
#define TS_MS           10U
#define MAX_VEL_IMP_S   1506.0f     /* Limite velocità motore più lento (DX) [impulsi/s] */
#define VEL_FILTER_ALPHA 0.25f      /* Filtro EMA su velocità per ridurre quantizzazione */
#define FF_RAMP_REF     300.0f      /* Soglia rampa feedforward per riferimenti bassi */
#define DECEL_MAX_IMP_S2 3765.0f    /* Decelerazione max frenata smooth [impulsi/s^2] (~0.4 s da MAX_VEL_IMP_S a 0, equiv. 0.5 m/s^2) */
#define STOP_REF_DEADBAND 1.0f      /* Soglia riferimento nullo per reset PI [impulsi/s] */
#define STOP_VEL_DEADBAND 30.0f     /* Soglia velocità EMA ferma (> 1 imp/10ms * alpha) [impulsi/s] */
#define USE_CAN_REF     1           /* 1: riferimenti da CAN (0x030), 0: sequenza a gradini di test */
#define MAX_PWM_PCT     63.0f       /* Limite duty cycle Sabertooth [%] (~7 V medi su batteria 11.1 V) */

/* Parametri PI Motore Sinistro (TIM3) */
#define KP_SX           0.1261f     /* % / (imp/s) */
#define KI_SX           2.1891f     /* % / imp */
#define FF_SX           19.0f       /* Feedforward zona morta [%] */

/* Parametri PI Motore Destro (TIM4) */
#define KP_DX           0.1354f     /* % / (imp/s) */
#define KI_DX           2.2124f     /* % / imp */
#define FF_DX           24.5f       /* Feedforward zona morta [%] */

/* Private typedef -----------------------------------------------------------*/
typedef struct
{
  float ref;
  uint8_t braking;
} DecelRampState;

/* Private variables ---------------------------------------------------------*/
/* Variabili globali per acquisizione/controllo in STM32CubeMonitor */
volatile float ref_vel_sx  = 500.0f;  /* Riferimento velocità SX [impulsi/s] */
volatile float ref_vel_dx  = 500.0f;  /* Riferimento velocità DX [impulsi/s] */
volatile float ramp_vel_sx = 0.0f;    /* Riferimento dopo rampa decelerazione SX [impulsi/s] */
volatile float ramp_vel_dx = 0.0f;    /* Riferimento dopo rampa decelerazione DX [impulsi/s] */
volatile float vel_sx     = 0.0f;   /* Velocità misurata SX [impulsi/s] */
volatile float vel_dx     = 0.0f;   /* Velocità misurata DX [impulsi/s] */
volatile float err_sx     = 0.0f;   /* Errore velocità SX [impulsi/s] */
volatile float err_dx     = 0.0f;   /* Errore velocità DX [impulsi/s] */
volatile float pwm_sx     = 0.0f;   /* Comando PWM SX [-100..100 %] */
volatile float pwm_dx     = 0.0f;   /* Comando PWM DX [-100..100 %] */

#if !CAN_PAIR_TEST_MODE
/* Stato interno regolatori PI e rampe di decelerazione */
static float integral_sx = 0.0f;
static float integral_dx = 0.0f;
static DecelRampState ramp_sx = {0.0f, 0u};
static DecelRampState ramp_dx = {0.0f, 0u};
static uint16_t prev_cnt_sx = 0;
static uint16_t prev_cnt_dx = 0;
#endif

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
#if CAN_PAIR_TEST_MODE
static void g40_pair_test_run(void);
#else
static float ClampFloat(float val, float min_val, float max_val);
static float AbsFloat(float val);
static float ApplyDecelRamp(DecelRampState *state, float target, float meas, float decel_max);
static float ComputePI(float ref, float meas, float kp, float ki, float ff_val, float *integral, float *err_out);
#endif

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
#if CAN_PAIR_TEST_MODE
  MX_USART2_UART_Init();
  MX_FDCAN2_Init();
  Sabertooth_StopAll();
  CanG40_Init();
  g40_pair_test_run();
#else
  MX_TIM3_Init();
  MX_TIM4_Init();
  MX_FDCAN2_Init();

  /* Avvio encoder su TIM3 (SX) e TIM4 (DX) */
  HAL_TIM_Encoder_Start(&htim3, TIM_CHANNEL_ALL);
  HAL_TIM_Encoder_Start(&htim4, TIM_CHANNEL_ALL);

  prev_cnt_sx = (uint16_t)__HAL_TIM_GET_COUNTER(&htim3);
  prev_cnt_dx = (uint16_t)__HAL_TIM_GET_COUNTER(&htim4);

  /* Sabertooth in Packetized Serial: autobaud, motori fermi e timeout seriale
   * partono dal ciclo dopo 1,5 s, senza bloccare CAN ed encoder */
  Sabertooth_Init();

  /* CAN su FDCAN2: filtro e avvio (dopo MX_FDCAN2_Init) */
  CanG40_Init();

  uint32_t start_tick = HAL_GetTick();
  uint32_t last_tick = start_tick;

  /* Infinite loop */
  while (1)
  {
    uint32_t now = HAL_GetTick();
    if ((now - last_tick) >= TS_MS)
    {
      last_tick += TS_MS;

      /* Frame CAN, timeout comandi e invio stato 0x050 (sempre, anche coi gradini) */
      CanG40_Poll(now, vel_sx, vel_dx);

#if USE_CAN_REF
      /* Riferimenti dal master (0x030); a 0 con stop 0x010 o comandi scaduti */
      ref_vel_sx = CanG40_RefSx();
      ref_vel_dx = CanG40_RefDx();
#else
      /* Sequenza automatica a gradini: 3s a 0%, 3s al 50%, 3s al 100%, poi stop */
      uint32_t elapsed = now - start_tick;
      if (elapsed < 3000U)
      {
        ref_vel_sx = 0.0f;
        ref_vel_dx = 0.0f;
      }
      else if (elapsed < 6000U)
      {
        ref_vel_sx = 0.5f * MAX_VEL_IMP_S;
        ref_vel_dx = 0.5f * MAX_VEL_IMP_S;
      }
      else if (elapsed < 9000U)
      {
        ref_vel_sx = MAX_VEL_IMP_S;
        ref_vel_dx = MAX_VEL_IMP_S;
      }
      else
      {
        ref_vel_sx = 0.0f;
        ref_vel_dx = 0.0f;
      }
#endif

      /* 1. Lettura delta encoder (gestione automatica overflow 16-bit) */
      uint16_t cnt_sx = (uint16_t)__HAL_TIM_GET_COUNTER(&htim3);
      uint16_t cnt_dx = (uint16_t)__HAL_TIM_GET_COUNTER(&htim4);

      int16_t delta_sx = (int16_t)(cnt_sx - prev_cnt_sx);
      int16_t delta_dx = (int16_t)(cnt_dx - prev_cnt_dx);

      prev_cnt_sx = cnt_sx;
      prev_cnt_dx = cnt_dx;

      /* Velocità in impulsi/secondo con filtro passa-basso EMA */
      float raw_vel_sx = (float)delta_sx / TS_SEC;
      float raw_vel_dx = (float)delta_dx / TS_SEC;
      vel_sx = VEL_FILTER_ALPHA * raw_vel_sx + (1.0f - VEL_FILTER_ALPHA) * vel_sx;
      vel_dx = VEL_FILTER_ALPHA * raw_vel_dx + (1.0f - VEL_FILTER_ALPHA) * vel_dx;

      uint8_t motors_stop = 0u;
#if USE_CAN_REF
      if (CanG40_MotorsEnabled() == 0u)
      {
        motors_stop = 1u;
      }
#endif

      if (motors_stop != 0u)
      {
        /* Stop immediato (0x010, timeout o ENABLE spento): PWM a 0, rampe e integrali
         * azzerati senza eseguire ApplyDecelRamp/ComputePI (evita valori intermedi in RAM). */
        ramp_sx.ref = 0.0f;
        ramp_sx.braking = 0u;
        ramp_dx.ref = 0.0f;
        ramp_dx.braking = 0u;
        ramp_vel_sx = 0.0f;
        ramp_vel_dx = 0.0f;
        integral_sx = 0.0f;
        integral_dx = 0.0f;
        err_sx = 0.0f;
        err_dx = 0.0f;
        pwm_sx = 0.0f;
        pwm_dx = 0.0f;
      }
      else
      {
        /* 2. Saturazione riferimenti al limite del motore più lento */
        float r_sx = ClampFloat(ref_vel_sx, -MAX_VEL_IMP_S, MAX_VEL_IMP_S);
        float r_dx = ClampFloat(ref_vel_dx, -MAX_VEL_IMP_S, MAX_VEL_IMP_S);

        /* 2b. Frenata smooth: rampa di decelerazione v(t) = v0 - a_max * t */
        r_sx = ApplyDecelRamp(&ramp_sx, r_sx, vel_sx, DECEL_MAX_IMP_S2);
        r_dx = ApplyDecelRamp(&ramp_dx, r_dx, vel_dx, DECEL_MAX_IMP_S2);
        ramp_vel_sx = r_sx;
        ramp_vel_dx = r_dx;

        /* 3. Calcolo regolatori PI indipendenti con feedforward e anti-windup */
        float e_sx = 0.0f;
        float e_dx = 0.0f;
        pwm_sx = ComputePI(r_sx, vel_sx, KP_SX, KI_SX, FF_SX, &integral_sx, &e_sx);
        pwm_dx = ComputePI(r_dx, vel_dx, KP_DX, KI_DX, FF_DX, &integral_dx, &e_dx);
        err_sx = e_sx;
        err_dx = e_dx;
      }

      /* 4. Limite di sicurezza tensione motori e invio al driver 2x12 tramite LPUART1 */
      pwm_sx = ClampFloat(pwm_sx, -MAX_PWM_PCT, MAX_PWM_PCT);
      pwm_dx = ClampFloat(pwm_dx, -MAX_PWM_PCT, MAX_PWM_PCT);
      Sabertooth_Drive(pwm_sx, pwm_dx);
    }
  }
#endif
}

#if CAN_PAIR_TEST_MODE

static void g40_uart_print(const char *msg)
{
  size_t len = strlen(msg);
  if (len > 0u)
  {
    (void)HAL_UART_Transmit(&huart2, (uint8_t *)msg, (uint16_t)len, 20u);
  }
}

static void g40_pair_test_run(void)
{
  FDCAN_RxHeaderTypeDef rx_hdr;
  FDCAN_TxHeaderTypeDef tx_hdr = {0};
  uint8_t rx_data[CAN_COMM_DLC];
  uint8_t tx_data[CAN_COMM_DLC];
  uint8_t tx_seq = 0u;
  uint32_t last_err_ms = HAL_GetTick();
  uint32_t last_err_print_ms = last_err_ms;
  char buf[128];

  tx_hdr.Identifier          = CAN_ID_MOTOR_STATUS;
  tx_hdr.IdType              = FDCAN_STANDARD_ID;
  tx_hdr.TxFrameType         = FDCAN_DATA_FRAME;
  tx_hdr.DataLength          = FDCAN_DLC_BYTES_8;
  tx_hdr.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
  tx_hdr.BitRateSwitch       = FDCAN_BRS_OFF;
  tx_hdr.FDFormat            = FDCAN_CLASSIC_CAN;
  tx_hdr.TxEventFifoControl  = FDCAN_NO_TX_EVENTS;
  tx_hdr.MessageMarker       = 0u;

  g40_uart_print("[G40] CAN_PAIR_TEST_MODE attivo (FDCAN2 500k, filtro 0x010/0x030)\r\n");

  while (1)
  {
    uint32_t now = HAL_GetTick();

    while (HAL_FDCAN_GetRxFifoFillLevel(&hfdcan2, FDCAN_RX_FIFO0) > 0u)
    {
      if (HAL_FDCAN_GetRxMessage(&hfdcan2, FDCAN_RX_FIFO0, &rx_hdr, rx_data) != HAL_OK)
      {
        break;
      }
      if ((rx_hdr.IdType != FDCAN_STANDARD_ID) || (rx_hdr.DataLength != FDCAN_DLC_BYTES_8))
      {
        g_can_g40_stats.rx_other++;
        continue;
      }
      if (rx_hdr.Identifier == CAN_ID_MOTOR_CMD)
      {
        uint8_t rx_seq = can_comm_seq(rx_data);
        if (can_comm_crc_ok(CAN_ID_MOTOR_CMD, rx_data) == 0u)
        {
          g_can_g40_stats.crc_err++;
          (void)snprintf(buf, sizeof(buf), "[G40] RX CRC ERR (ID=0x030, seq=%u)\r\n", (unsigned)rx_seq);
          g40_uart_print(buf);
          continue;
        }
        can_seq_update((CanSeqTrack *)&g_can_g40_stats.motor_cmd, rx_seq);
        HAL_GPIO_TogglePin(LD2_GPIO_Port, LD2_Pin);

        CanMotorStatus st = {0, 0, 0u, rx_seq};
        can_comm_pack_motor_status(tx_data, &st, tx_seq);
        uint8_t sent = 0u;
        if ((HAL_FDCAN_GetTxFifoFreeLevel(&hfdcan2) > 0u) &&
            (HAL_FDCAN_AddMessageToTxFifoQ(&hfdcan2, &tx_hdr, tx_data) == HAL_OK))
        {
          g_can_g40_stats.tx_ok++;
          sent = 1u;
        }
        else
        {
          g_can_g40_stats.tx_fail++;
        }
        (void)snprintf(buf, sizeof(buf),
                       "[G40] RX OK da H7 (ID=0x030, seq=%u) -> TX 0x050 (seq=%u, %s)\r\n",
                       (unsigned)rx_seq,
                       (unsigned)tx_seq,
                       (sent != 0u) ? "OK" : "ERR");
        g40_uart_print(buf);
        tx_seq++;
      }
      else if (rx_hdr.Identifier == CAN_ID_STOP)
      {
        uint8_t rx_seq = can_comm_seq(rx_data);
        can_seq_update((CanSeqTrack *)&g_can_g40_stats.stop, rx_seq);
        (void)snprintf(buf, sizeof(buf), "[G40] RX STOP (ID=0x010, seq=%u)\r\n", (unsigned)rx_seq);
        g40_uart_print(buf);
      }
      else
      {
        g_can_g40_stats.rx_other++;
      }
    }

    if ((now - last_err_ms) >= 500u)
    {
      FDCAN_ErrorCountersTypeDef ec;
      FDCAN_ProtocolStatusTypeDef ps;
      last_err_ms = now;

      if (HAL_FDCAN_GetErrorCounters(&hfdcan2, &ec) == HAL_OK)
      {
        g_can_g40_stats.tec = (uint8_t)ec.TxErrorCnt;
        g_can_g40_stats.rec = (uint8_t)ec.RxErrorCnt;
      }
      if ((HAL_FDCAN_GetProtocolStatus(&hfdcan2, &ps) == HAL_OK) && (ps.BusOff != 0u))
      {
        g_can_g40_stats.bus_off++;
        (void)snprintf(buf, sizeof(buf),
                       "[G40] FDCAN BUS_OFF! TEC=%lu REC=%lu -> recovery\r\n",
                       (unsigned long)ec.TxErrorCnt,
                       (unsigned long)ec.RxErrorCnt);
        g40_uart_print(buf);
        if (HAL_FDCAN_Stop(&hfdcan2) == HAL_OK)
        {
          CanG40_Init();
        }
      }
      else if (((g_can_g40_stats.tec > 0u) || (g_can_g40_stats.rec > 0u)) &&
               ((now - last_err_print_ms) >= 1000u))
      {
        last_err_print_ms = now;
        (void)snprintf(buf, sizeof(buf),
                       "[G40] FDCAN ERR: TEC=%u REC=%u\r\n",
                       (unsigned)g_can_g40_stats.tec,
                       (unsigned)g_can_g40_stats.rec);
        g40_uart_print(buf);
      }
    }
  }
}

#else

static float ClampFloat(float val, float min_val, float max_val)
{
  if (val > max_val) return max_val;
  if (val < min_val) return min_val;
  return val;
}

static float AbsFloat(float val)
{
  return (val < 0.0f) ? -val : val;
}

static float ApplyDecelRamp(DecelRampState *state, float target, float meas, float decel_max)
{
  float max_step = decel_max * TS_SEC;

  if (state->ref > 0.0f && target < state->ref)
  {
    float stop_lim = (target > 0.0f) ? target : 0.0f;
    float v0 = state->braking ? state->ref : ClampFloat(meas, stop_lim, state->ref);
    float next = v0 - max_step;

    if (next <= stop_lim)
    {
      state->ref = stop_lim;
      state->braking = 0u;
    }
    else
    {
      state->ref = next;
      state->braking = 1u;
    }
  }
  else if (state->ref < 0.0f && target > state->ref)
  {
    float stop_lim = (target < 0.0f) ? target : 0.0f;
    float v0 = state->braking ? state->ref : ClampFloat(meas, state->ref, stop_lim);
    float next = v0 + max_step;

    if (next >= stop_lim)
    {
      state->ref = stop_lim;
      state->braking = 0u;
    }
    else
    {
      state->ref = next;
      state->braking = 1u;
    }
  }
  else
  {
    state->ref = target;
    state->braking = 0u;
  }

  return state->ref;
}

static float ComputePI(float ref, float meas, float kp, float ki, float ff_val, float *integral, float *err_out)
{
  float err = ref - meas;
  *err_out = err;

  /* Deadzone di arresto: azzera integrale e PWM quando riferimento è nullo e
   * la velocità EMA è sotto soglia di fermo (evita PWM residuo da decadimento
   * asintotico EMA o dopo stallo/taglio batteria). */
  if (AbsFloat(ref) < STOP_REF_DEADBAND && AbsFloat(meas) < STOP_VEL_DEADBAND)
  {
    *integral = 0.0f;
    return 0.0f;
  }

  float p_term = kp * err;
  float i_next = *integral + (ki * err * TS_SEC);

  float ff = 0.0f;
  if (ref > 0.1f)
  {
    ff = (ref < FF_RAMP_REF) ? (ff_val * (ref / FF_RAMP_REF)) : ff_val;
  }
  else if (ref < -0.1f)
  {
    ff = (ref > -FF_RAMP_REF) ? (ff_val * (ref / FF_RAMP_REF)) : -ff_val;
  }

  float u = p_term + i_next + ff;

  /* Anti-windup per clamping con scarico dell'integrale:
   * in saturazione congela l'integrale solo se l'errore spinge ulteriormente
   * in saturazione; consente lo scarico quando l'errore ha segno opposto. */
  if (u > MAX_PWM_PCT)
  {
    u = MAX_PWM_PCT;
    if (err < 0.0f)
    {
      *integral = i_next;
    }
  }
  else if (u < -MAX_PWM_PCT)
  {
    u = -MAX_PWM_PCT;
    if (err > 0.0f)
    {
      *integral = i_next;
    }
  }
  else
  {
    *integral = i_next;
  }

  return u;
}
#endif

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
  /* Packetized Serial: velocità 0 a tutti e due i motori (poi scatta comunque
   * il timeout seriale del Sabertooth).
   * Se LPUART1 non è ancora inizializzata la HAL non trasmette nulla. */
  Sabertooth_StopAll();
  __disable_irq();
  while (1)
  {
  }
}
