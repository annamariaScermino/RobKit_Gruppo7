/**
 * @file    input_manager.cpp
 * @brief   Implementazione lettura ADC joystick e gestione pulsanti in interrupt.
 */
#include "input_manager.h"
#include "controller_config.h"

#include <Arduino.h>
#include <math.h>
#include "esp_timer.h"

#define NUM_AXES     4u
#define NUM_SWITCHES 2u
#define NUM_BUTTONS  3u

static const uint8_t AXIS_PINS[NUM_AXES] = {
  PIN_J1_VRX, PIN_J1_VRY, PIN_J2_VRX, PIN_J2_VRY
};

static const uint16_t AXIS_MIN_MV[NUM_AXES] = {
  JOY_J1_X_MIN_MV, JOY_J1_Y_MIN_MV, JOY_J2_X_MIN_MV, JOY_J2_Y_MIN_MV
};

static const uint16_t AXIS_MAX_MV[NUM_AXES] = {
  JOY_J1_X_MAX_MV, JOY_J1_Y_MAX_MV, JOY_J2_X_MAX_MV, JOY_J2_Y_MAX_MV
};

static const bool AXIS_INVERT[NUM_AXES] = {
  (JOY_J1_X_INVERT != 0),
  (JOY_J1_Y_INVERT != 0),
  (JOY_J2_X_INVERT != 0),
  (JOY_J2_Y_INVERT != 0)
};

/* Applica la curva expo solo al joystick velocita' (J2), lasciando lineare J1 (sterzo atan2) */
static const bool AXIS_USE_EXPO[NUM_AXES] = {
  false, false, true, true
};

static const uint8_t SW_PINS[NUM_SWITCHES] = {
  PIN_J1_SW, PIN_J2_SW
};

static const uint8_t BTN_PINS[NUM_BUTTONS] = {
  PIN_BTN_1, PIN_BTN_2, PIN_BTN_3
};

static uint16_t axis_center_mv[NUM_AXES] = { 1650u, 1650u, 1650u, 1650u };
#if JOY_EMA_ENABLED
static float    axis_ema_mv[NUM_AXES]    = { 1650.0f, 1650.0f, 1650.0f, 1650.0f };
#endif

/* Stato condiviso con le ISR dei 3 pulsanti (fronti FALLING catturati in hardware) */
static portMUX_TYPE isr_mux = portMUX_INITIALIZER_UNLOCKED;
static volatile uint8_t isr_btn_edges = 0u;

/* Stato del debouncer a stati (conferma pressione + conferma rilascio stabile) */
static bool     btn_debounced_pressed[NUM_BUTTONS] = { false, false, false };
static bool     btn_press_tracking[NUM_BUTTONS]    = { false, false, false };
static bool     btn_release_tracking[NUM_BUTTONS]  = { false, false, false };
static uint32_t btn_press_start_ms[NUM_BUTTONS]    = { 0u, 0u, 0u };
static uint32_t btn_release_start_ms[NUM_BUTTONS]  = { 0u, 0u, 0u };

/**
 * ISR hardware sui fronti FALLING: registra l'evento in modo atomico senza bloccare.
 * Il filtro anti-rimbalzo completo (stabilità pressione + stabilità rilascio) gira
 * in input_manager_poll_buttons() ad ogni iterazione del loop.
 */
static void IRAM_ATTR handle_button_isr(uint8_t idx)
{
  portENTER_CRITICAL_ISR(&isr_mux);
  isr_btn_edges |= (uint8_t)(1u << idx);
  portEXIT_CRITICAL_ISR(&isr_mux);
}

static void IRAM_ATTR isr_btn_0(void) { handle_button_isr(0u); }
static void IRAM_ATTR isr_btn_1(void) { handle_button_isr(1u); }
static void IRAM_ATTR isr_btn_2(void) { handle_button_isr(2u); }

/**
 * Legge un canale ADC in millivolt (calibrazione eFuse ESP32-S3) mediando
 * `samples` letture consecutive.
 */
static uint16_t read_adc_mv_avg(uint8_t pin, uint8_t samples)
{
  uint32_t acc = 0u;
  for (uint8_t i = 0u; i < samples; i++)
  {
    acc += analogReadMilliVolts(pin);
  }
  return (uint16_t)(acc / samples);
}

/**
 * Curva progressiva (Expo): y = (1 - alpha) * x + alpha * x^3.
 * Mantiene il segno e il range [-1.0, +1.0].
 */
static float apply_expo(float x, float alpha)
{
  return ((1.0f - alpha) * x) + (alpha * x * x * x);
}

/**
 * Converte la tensione in mV in [-JOY_SCALE_MAX, +JOY_SCALE_MAX] applicando:
 *  - calibrazione centro + estremi min/max reali
 *  - zona morta in mV
 *  - inversione asse (per joystick ruotati di 180 gradi)
 *  - curva expo opzionale (solo per il joystick velocita')
 */
static int16_t normalize_axis(uint16_t mv,
                              uint16_t min_mv,
                              uint16_t center_mv,
                              uint16_t max_mv,
                              bool invert,
                              bool use_expo)
{
  int32_t delta = (int32_t)mv - (int32_t)center_mv;

  if ((delta > -JOY_DEADZONE_MV) && (delta < JOY_DEADZONE_MV))
  {
    return 0;
  }

  float norm = 0.0f;
  if (delta > 0)
  {
    int32_t span = (int32_t)max_mv - (int32_t)center_mv - JOY_DEADZONE_MV;
    if (span <= 0)
    {
      norm = 1.0f;
    }
    else
    {
      norm = (float)(delta - JOY_DEADZONE_MV) / (float)span;
      if (norm > 1.0f)
      {
        norm = 1.0f;
      }
    }
  }
  else
  {
    int32_t span = (int32_t)center_mv - (int32_t)min_mv - JOY_DEADZONE_MV;
    if (span <= 0)
    {
      norm = -1.0f;
    }
    else
    {
      norm = (float)(delta + JOY_DEADZONE_MV) / (float)span;
      if (norm < -1.0f)
      {
        norm = -1.0f;
      }
    }
  }

  if (invert)
  {
    norm = -norm;
  }

  if (use_expo)
  {
    norm = apply_expo(norm, JOY_SPEED_EXPO);
  }

  int32_t scaled = lroundf(norm * (float)JOY_SCALE_MAX);
  if (scaled > JOY_SCALE_MAX)
  {
    scaled = JOY_SCALE_MAX;
  }
  else if (scaled < -JOY_SCALE_MAX)
  {
    scaled = -JOY_SCALE_MAX;
  }
  return (int16_t)scaled;
}

void input_manager_init(void)
{
  analogReadResolution(ADC_RESOLUTION_BITS);
  analogSetAttenuation(ADC_11db);

  for (uint8_t i = 0u; i < NUM_AXES; i++)
  {
    pinMode(AXIS_PINS[i], INPUT);
    axis_center_mv[i] = read_adc_mv_avg(AXIS_PINS[i], CALIB_SAMPLES);
#if JOY_EMA_ENABLED
    axis_ema_mv[i] = (float)axis_center_mv[i];
#endif
  }

  Serial.printf("[INPUT] Centri calibrati (mV): J1=(%u,%u) J2=(%u,%u)\n",
                axis_center_mv[0], axis_center_mv[1],
                axis_center_mv[2], axis_center_mv[3]);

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

uint8_t input_manager_poll_buttons(void)
{
  const uint32_t now_ms = millis();
  uint8_t isr_flags = 0u;

  portENTER_CRITICAL(&isr_mux);
  isr_flags = isr_btn_edges;
  isr_btn_edges = 0u;
  portEXIT_CRITICAL(&isr_mux);

  uint8_t confirmed_events = 0u;

  for (uint8_t i = 0u; i < NUM_BUTTONS; i++)
  {
    const bool raw_pressed = (digitalRead(BTN_PINS[i]) == LOW);
    const uint32_t press_ms = (i == 2u) ? BTN_ESTOP_DEBOUNCE_MS : BTN_DEBOUNCE_PRESS_MS;

    if (!btn_debounced_pressed[i])
    {
      /* Pulsante a riposo: richiede LOW stabile per press_ms (filtra disturbi e rimbalzi) */
      if (raw_pressed)
      {
        if (!btn_press_tracking[i])
        {
          btn_press_tracking[i] = true;
          btn_press_start_ms[i] = now_ms;
        }
        else if ((now_ms - btn_press_start_ms[i]) >= press_ms)
        {
          btn_debounced_pressed[i] = true;
          btn_press_tracking[i]    = false;
          btn_release_tracking[i]  = false;
          confirmed_events |= (uint8_t)(1u << i);
        }
      }
      else
      {
        (void)isr_flags;
        btn_press_tracking[i] = false;
      }
    }
    else
    {
      /* Pulsante gia' premuto: ignora rimbalzi finche' non resta HIGH stabile per BTN_DEBOUNCE_RELEASE_MS */
      if (!raw_pressed)
      {
        if (!btn_release_tracking[i])
        {
          btn_release_tracking[i] = true;
          btn_release_start_ms[i] = now_ms;
        }
        else if ((now_ms - btn_release_start_ms[i]) >= BTN_DEBOUNCE_RELEASE_MS)
        {
          btn_debounced_pressed[i] = false;
          btn_release_tracking[i]  = false;
          btn_press_tracking[i]    = false;
        }
      }
      else
      {
        btn_release_tracking[i] = false;
      }
    }
  }

  return confirmed_events;
}

uint8_t input_manager_get_button_state(void)
{
  uint8_t mask = 0u;
  for (uint8_t i = 0u; i < NUM_BUTTONS; i++)
  {
    if (btn_debounced_pressed[i])
    {
      mask |= (uint8_t)(1u << i);
    }
  }
  return mask;
}

void input_manager_read(InputState *out, bool clear_events)
{
  if (out == nullptr)
  {
    return;
  }

  uint16_t mv[NUM_AXES];
  int16_t  axes[NUM_AXES];
  for (uint8_t i = 0u; i < NUM_AXES; i++)
  {
    uint16_t raw_mv = read_adc_mv_avg(AXIS_PINS[i], ADC_SAMPLES);
#if JOY_EMA_ENABLED
    axis_ema_mv[i] = (JOY_EMA_ALPHA * (float)raw_mv) + ((1.0f - JOY_EMA_ALPHA) * axis_ema_mv[i]);
    mv[i] = (uint16_t)lroundf(axis_ema_mv[i]);
#else
    mv[i] = raw_mv;
#endif
    axes[i] = normalize_axis(mv[i],
                             AXIS_MIN_MV[i],
                             axis_center_mv[i],
                             AXIS_MAX_MV[i],
                             AXIS_INVERT[i],
                             AXIS_USE_EXPO[i]);
  }

  out->j1_x    = axes[0];
  out->j1_y    = axes[1];
  out->j2_x    = axes[2];
  out->j2_y    = axes[3];
  out->j1_x_mv = mv[0];
  out->j1_y_mv = mv[1];
  out->j2_x_mv = mv[2];
  out->j2_y_mv = mv[3];

  uint8_t sw_mask = 0u;
  for (uint8_t i = 0u; i < NUM_SWITCHES; i++)
  {
    if (digitalRead(SW_PINS[i]) == LOW)
    {
      sw_mask |= (uint8_t)(1u << i);
    }
  }
  out->sw_state = sw_mask;

  out->btn_state  = input_manager_get_button_state();
  out->btn_events = 0u;
  (void)clear_events;
}
