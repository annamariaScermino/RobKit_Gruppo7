/**
  ******************************************************************************
  * @file    robokit_ultrasonic.c
  * @brief   Non-blocking 4-channel ultrasonic driver (TIM3 Input Capture) for STM32G4.
  ******************************************************************************
  */

#include "robokit_ultrasonic.h"
#include "main.h"
#include <stddef.h>

#define ROBOKIT_US_TRIG_US     (12U)
#define ROBOKIT_US_TIMEOUT_MS  (38U)
#define ROBOKIT_US_SLOT_MS     (60U)
#define ROBOKIT_US_MIN_US      (50U)
#define ROBOKIT_US_MAX_US      (30000U)

typedef enum
{
  US_ST_IDLE = 0U,
  US_ST_MEASURING = 1U
} UsPollState;

typedef enum
{
  US_ISR_IDLE = 0U,
  US_ISR_WAIT_RISE = 1U,
  US_ISR_WAIT_FALL = 2U
} UsIsrPhase;

typedef struct
{
  GPIO_TypeDef          *trig_port;
  uint16_t               trig_pin;
  GPIO_TypeDef          *echo_port;
  uint16_t               echo_pin;
  uint32_t               channel;
  HAL_TIM_ActiveChannel  active_channel;
  uint32_t               cc_flags;
  uint32_t               it_flag;
} UsSensorCfg;

static const UsSensorCfg s_cfg[ROBOKIT_US_COUNT] =
{
  {
    Trig1_GPIO_Port, Trig1_Pin,
    echo1_GPIO_Port, echo1_Pin,
    TIM_CHANNEL_1, HAL_TIM_ACTIVE_CHANNEL_1,
    TIM_FLAG_CC1 | TIM_FLAG_CC1OF, TIM_IT_CC1
  },
  {
    Trig2_GPIO_Port, Trig2_Pin,
    echo2_GPIO_Port, echo2_Pin,
    TIM_CHANNEL_2, HAL_TIM_ACTIVE_CHANNEL_2,
    TIM_FLAG_CC2 | TIM_FLAG_CC2OF, TIM_IT_CC2
  },
  {
    Trig3_GPIO_Port, Trig3_Pin,
    echo3_GPIO_Port, echo3_Pin,
    TIM_CHANNEL_3, HAL_TIM_ACTIVE_CHANNEL_3,
    TIM_FLAG_CC3 | TIM_FLAG_CC3OF, TIM_IT_CC3
  },
  {
    Trig4_GPIO_Port, Trig4_Pin,
    echo4_GPIO_Port, echo4_Pin,
    TIM_CHANNEL_4, HAL_TIM_ACTIVE_CHANNEL_4,
    TIM_FLAG_CC4 | TIM_FLAG_CC4OF, TIM_IT_CC4
  }
};

volatile RobokitUsData g_us_data;

static TIM_HandleTypeDef *s_htim = NULL;
static uint8_t            s_initialized = 0U;
static UsPollState        s_state = US_ST_IDLE;
static uint32_t           s_slot_start_ms = 0U;

static volatile uint8_t    s_active = 0U;
static volatile UsIsrPhase s_isr_phase = US_ISR_IDLE;
static volatile uint16_t   s_isr_rise_us = 0U;
static volatile uint16_t   s_isr_width_us = 0U;
static volatile uint8_t    s_isr_done = 0U;

int32_t Robokit_Ultrasonic_Init(TIM_HandleTypeDef *htim)
{
  RCC_ClkInitTypeDef clk_cfg;
  uint32_t flash_latency = 0U;
  uint32_t tim_clk = 0U;
  uint32_t psc = 0U;

  if (htim == NULL)
  {
    return ROBOKIT_US_ERR_PARAM;
  }

  if (s_initialized != 0U)
  {
    return ROBOKIT_US_OK;
  }

  HAL_RCC_GetClockConfig(&clk_cfg, &flash_latency);
  tim_clk = HAL_RCC_GetPCLK1Freq();
  if (clk_cfg.APB1CLKDivider != RCC_HCLK_DIV1)
  {
    tim_clk *= 2U;
  }
  psc = (tim_clk >= 1000000U) ? ((tim_clk / 1000000U) - 1U) : 0U;

  __HAL_TIM_DISABLE(htim);
  __HAL_TIM_SET_PRESCALER(htim, psc);
  __HAL_TIM_SET_AUTORELOAD(htim, 0xFFFFU);
  __HAL_TIM_SET_COUNTER(htim, 0U);
  htim->Instance->EGR = TIM_EGR_UG;
  __HAL_TIM_CLEAR_FLAG(htim, TIM_FLAG_UPDATE |
                             TIM_FLAG_CC1 | TIM_FLAG_CC2 | TIM_FLAG_CC3 | TIM_FLAG_CC4 |
                             TIM_FLAG_CC1OF | TIM_FLAG_CC2OF | TIM_FLAG_CC3OF | TIM_FLAG_CC4OF);

  for (uint8_t i = 0U; i < ROBOKIT_US_COUNT; i++)
  {
    __HAL_TIM_SET_CAPTUREPOLARITY(htim, s_cfg[i].channel, TIM_INPUTCHANNELPOLARITY_BOTHEDGE);
    HAL_GPIO_WritePin(s_cfg[i].trig_port, s_cfg[i].trig_pin, GPIO_PIN_RESET);
    g_us_data.dist_cm[i] = -1.0f;
    g_us_data.echo_us[i] = 0U;
    g_us_data.valid[i] = 0U;
    g_us_data.ok_cnt[i] = 0U;
    g_us_data.timeout_cnt[i] = 0U;
  }

  HAL_NVIC_SetPriority(TIM3_IRQn, 5U, 0U);
  HAL_NVIC_EnableIRQ(TIM3_IRQn);

  s_htim = htim;
  s_active = 0U;
  s_state = US_ST_IDLE;
  s_isr_phase = US_ISR_IDLE;
  s_isr_done = 0U;
  s_slot_start_ms = HAL_GetTick();
  s_initialized = 1U;

  return ROBOKIT_US_OK;
}

void Robokit_Ultrasonic_Poll(uint32_t now_ms)
{
  uint8_t idx = s_active;

  if ((s_initialized == 0U) || (s_htim == NULL))
  {
    return;
  }

  if (s_state == US_ST_IDLE)
  {
    if ((now_ms - s_slot_start_ms) >= ROBOKIT_US_SLOT_MS)
    {
      s_isr_phase = US_ISR_WAIT_RISE;
      s_isr_done = 0U;
      s_isr_width_us = 0U;
      __HAL_TIM_CLEAR_FLAG(s_htim, s_cfg[idx].cc_flags);

      if (HAL_TIM_IC_Start_IT(s_htim, s_cfg[idx].channel) != HAL_OK)
      {
        g_us_data.echo_us[idx] = 0U;
        g_us_data.dist_cm[idx] = -1.0f;
        g_us_data.valid[idx] = 0U;
        g_us_data.timeout_cnt[idx]++;
        s_active = (uint8_t)((idx + 1U) % ROBOKIT_US_COUNT);
        s_slot_start_ms = now_ms;
        return;
      }

      uint16_t t0 = (uint16_t)__HAL_TIM_GET_COUNTER(s_htim);
      HAL_GPIO_WritePin(s_cfg[idx].trig_port, s_cfg[idx].trig_pin, GPIO_PIN_SET);
      while ((uint16_t)((uint16_t)__HAL_TIM_GET_COUNTER(s_htim) - t0) < ROBOKIT_US_TRIG_US)
      {
      }
      HAL_GPIO_WritePin(s_cfg[idx].trig_port, s_cfg[idx].trig_pin, GPIO_PIN_RESET);

      s_slot_start_ms = now_ms;
      s_state = US_ST_MEASURING;
    }
  }
  else
  {
    if (s_isr_done != 0U)
    {
      (void)HAL_TIM_IC_Stop_IT(s_htim, s_cfg[idx].channel);
      uint16_t width_us = s_isr_width_us;
      g_us_data.echo_us[idx] = width_us;

      if ((width_us >= ROBOKIT_US_MIN_US) && (width_us <= ROBOKIT_US_MAX_US))
      {
        g_us_data.dist_cm[idx] = (float)width_us / 58.0f;
        g_us_data.valid[idx] = 1U;
        g_us_data.ok_cnt[idx]++;
      }
      else
      {
        g_us_data.dist_cm[idx] = -1.0f;
        g_us_data.valid[idx] = 0U;
        g_us_data.timeout_cnt[idx]++;
      }

      s_active = (uint8_t)((idx + 1U) % ROBOKIT_US_COUNT);
      s_state = US_ST_IDLE;
    }
    else if ((now_ms - s_slot_start_ms) >= ROBOKIT_US_TIMEOUT_MS)
    {
      (void)HAL_TIM_IC_Stop_IT(s_htim, s_cfg[idx].channel);
      s_isr_phase = US_ISR_IDLE;
      g_us_data.echo_us[idx] = 0U;
      g_us_data.dist_cm[idx] = -1.0f;
      g_us_data.valid[idx] = 0U;
      g_us_data.timeout_cnt[idx]++;
      s_active = (uint8_t)((idx + 1U) % ROBOKIT_US_COUNT);
      s_state = US_ST_IDLE;
    }
  }
}

int32_t Robokit_Ultrasonic_Get_Cm(uint8_t index, float *dist_cm)
{
  if ((index >= ROBOKIT_US_COUNT) || (dist_cm == NULL))
  {
    return ROBOKIT_US_ERR_PARAM;
  }

  if (s_initialized == 0U)
  {
    return ROBOKIT_US_ERR_NO_INIT;
  }

  if (g_us_data.valid[index] == 0U)
  {
    return ROBOKIT_US_ERR_INVALID;
  }

  *dist_cm = g_us_data.dist_cm[index];
  return ROBOKIT_US_OK;
}

void HAL_TIM_IC_CaptureCallback(TIM_HandleTypeDef *htim)
{
  if ((s_htim == NULL) || (htim->Instance != s_htim->Instance))
  {
    return;
  }

  uint8_t idx = s_active;
  if ((idx >= ROBOKIT_US_COUNT) || (htim->Channel != s_cfg[idx].active_channel))
  {
    return;
  }

  uint16_t cap = (uint16_t)HAL_TIM_ReadCapturedValue(htim, s_cfg[idx].channel);
  GPIO_PinState level = HAL_GPIO_ReadPin(s_cfg[idx].echo_port, s_cfg[idx].echo_pin);

  if ((s_isr_phase == US_ISR_WAIT_RISE) && (level == GPIO_PIN_SET))
  {
    s_isr_rise_us = cap;
    s_isr_phase = US_ISR_WAIT_FALL;
  }
  else if ((s_isr_phase == US_ISR_WAIT_FALL) && (level == GPIO_PIN_RESET))
  {
    s_isr_width_us = (uint16_t)(cap - s_isr_rise_us);
    s_isr_phase = US_ISR_IDLE;
    s_isr_done = 1U;
    __HAL_TIM_DISABLE_IT(htim, s_cfg[idx].it_flag);
  }
}
