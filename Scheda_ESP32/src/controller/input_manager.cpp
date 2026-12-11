/**
 * @file    input_manager.cpp
 * @brief   Implementazione lettura ADC joystick e gestione pulsanti in interrupt.
 */
#include "input_manager.h"
#include "controller_config.h"

#include <Arduino.h>
#include "esp_timer.h"

#define NUM_AXES     4u
#define NUM_SWITCHES 2u
#define NUM_BUTTONS  3u

static const uint8_t AXIS_PINS[NUM_AXES] = {
  PIN_J1_VRX, PIN_J1_VRY, PIN_J2_VRX, PIN_J2_VRY
};

static const uint8_t SW_PINS[NUM_SWITCHES] = {
  PIN_J1_SW, PIN_J2_SW
};

static const uint8_t BTN_PINS[NUM_BUTTONS] = {
  PIN_BTN_1, PIN_BTN_2, PIN_BTN_3
};

static uint16_t axis_center[NUM_AXES] = { 2048u, 2048u, 2048u, 2048u };

/* Stato condiviso con le ISR dei 3 pulsanti */
static portMUX_TYPE isr_mux = portMUX_INITIALIZER_UNLOCKED;
static volatile uint8_t isr_btn_events = 0u;
static volatile int64_t isr_last_us[NUM_BUTTONS] = { 0, 0, 0 };

/**
 * Gestore comune per gli interrupt dei pulsanti con debounce temporale in us.
 */
static void IRAM_ATTR handle_button_isr(uint8_t idx)
{
  const int64_t now_us = esp_timer_get_time();

  portENTER_CRITICAL_ISR(&isr_mux);
  if ((now_us - isr_last_us[idx]) >= DEBOUNCE_US)
  {
    isr_last_us[idx] = now_us;
    isr_btn_events |= (uint8_t)(1u << idx);
  }
  portEXIT_CRITICAL_ISR(&isr_mux);
}

static void IRAM_ATTR isr_btn_0(void) { handle_button_isr(0u); }
static void IRAM_ATTR isr_btn_1(void) { handle_button_isr(1u); }
static void IRAM_ATTR isr_btn_2(void) { handle_button_isr(2u); }

/**
 * Legge un canale ADC mediando `samples` letture consecutive.
 */
static uint16_t read_adc_avg(uint8_t pin, uint8_t samples)
{
  uint32_t acc = 0u;
  for (uint8_t i = 0u; i < samples; i++)
  {
    acc += (uint32_t)analogRead(pin);
  }
  return (uint16_t)(acc / samples);
}

/**
 * Converte il valore ADC raw in [-JOY_SCALE_MAX, +JOY_SCALE_MAX] applicando
 * la calibrazione del centro e la zona morta.
 */
static int16_t normalize_axis(uint16_t raw, uint16_t center)
{
  int32_t delta = (int32_t)raw - (int32_t)center;

  if ((delta > -JOY_DEADZONE) && (delta < JOY_DEADZONE))
  {
    return 0;
  }

  if (delta > 0)
  {
    int32_t span = (int32_t)ADC_MAX_VALUE - (int32_t)center - JOY_DEADZONE;
    if (span <= 0)
    {
      return JOY_SCALE_MAX;
    }
    int32_t val = ((delta - JOY_DEADZONE) * JOY_SCALE_MAX) / span;
    return (int16_t)((val > JOY_SCALE_MAX) ? JOY_SCALE_MAX : val);
  }
  else
  {
    int32_t span = (int32_t)center - JOY_DEADZONE;
    if (span <= 0)
    {
      return -JOY_SCALE_MAX;
    }
    int32_t val = ((delta + JOY_DEADZONE) * JOY_SCALE_MAX) / span;
    return (int16_t)((val < -JOY_SCALE_MAX) ? -JOY_SCALE_MAX : val);
  }
}

void input_manager_init(void)
{
  analogReadResolution(ADC_RESOLUTION_BITS);
  analogSetAttenuation(ADC_11db);

  for (uint8_t i = 0u; i < NUM_AXES; i++)
  {
    pinMode(AXIS_PINS[i], INPUT);
    axis_center[i] = read_adc_avg(AXIS_PINS[i], CALIB_SAMPLES);
  }

  for (uint8_t i = 0u; i < NUM_SWITCHES; i++)
  {
    pinMode(SW_PINS[i], INPUT_PULLUP);
  }

  for (uint8_t i = 0u; i < NUM_BUTTONS; i++)
  {
    pinMode(BTN_PINS[i], INPUT_PULLUP);
  }

  attachInterrupt(digitalPinToInterrupt(PIN_BTN_1), isr_btn_0, FALLING);
  attachInterrupt(digitalPinToInterrupt(PIN_BTN_2), isr_btn_1, FALLING);
  attachInterrupt(digitalPinToInterrupt(PIN_BTN_3), isr_btn_2, FALLING);
}

void input_manager_read(InputState *out, bool clear_events)
{
  if (out == nullptr)
  {
    return;
  }

  int16_t axes[NUM_AXES];
  for (uint8_t i = 0u; i < NUM_AXES; i++)
  {
    uint16_t raw = read_adc_avg(AXIS_PINS[i], ADC_SAMPLES);
    axes[i] = normalize_axis(raw, axis_center[i]);
  }

  out->j1_x = axes[0];
  out->j1_y = axes[1];
  out->j2_x = axes[2];
  out->j2_y = axes[3];

  uint8_t sw_mask = 0u;
  for (uint8_t i = 0u; i < NUM_SWITCHES; i++)
  {
    if (digitalRead(SW_PINS[i]) == LOW)
    {
      sw_mask |= (uint8_t)(1u << i);
    }
  }
  out->sw_state = sw_mask;

  uint8_t btn_mask = 0u;
  for (uint8_t i = 0u; i < NUM_BUTTONS; i++)
  {
    if (digitalRead(BTN_PINS[i]) == LOW)
    {
      btn_mask |= (uint8_t)(1u << i);
    }
  }
  out->btn_state = btn_mask;

  portENTER_CRITICAL(&isr_mux);
  out->btn_events = isr_btn_events;
  if (clear_events)
  {
    isr_btn_events = 0u;
  }
  portEXIT_CRITICAL(&isr_mux);
}
