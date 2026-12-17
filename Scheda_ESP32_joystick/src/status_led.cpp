/**
 * @file    status_led.cpp
 * @brief   Implementazione non bloccante del LED RGB WS2812 integrato tramite neopixelWrite() (c'è sia in Arduino-ESP32 2.x, usato da PlatformIO, sia in 3.x).
 */
#include "status_led.h"
#include "controller_config.h"

#include <Arduino.h>

/* Semiperiodi di lampeggio (ms) per gli stati lampeggianti */
#define BLINK_HALF_PIVOT_MS     250u  /* Giallo lampeggiante (2 Hz) */
#define BLINK_HALF_ESTOP_MS     100u  /* Rosso lampeggiante veloce (5 Hz) */
#define BLINK_HALF_RECOVERY_MS  200u  /* Viola lampeggiante (2.5 Hz) */

static StatusLedMode current_mode   = LED_STATE_BOOT_CALIB;
static bool          blink_on       = true;
static uint32_t      last_toggle_ms = 0u;
static bool          initialized    = false;

static void write_mode_color(StatusLedMode mode, bool on)
{
  if (!on)
  {
    neopixelWrite(PIN_STATUS_LED, 0u, 0u, 0u);
    return;
  }

  const uint8_t b = (uint8_t)STATUS_LED_BRIGHT;
  switch (mode)
  {
    case LED_STATE_BOOT_CALIB: neopixelWrite(PIN_STATUS_LED, b,  b,  b ); break; /* Bianco */
    case LED_STATE_RUN_DIRECT: neopixelWrite(PIN_STATUS_LED, 0u, b,  0u); break; /* Verde */
    case LED_STATE_RUN_ROT180: neopixelWrite(PIN_STATUS_LED, 0u, 0u, b ); break; /* Blu */
    case LED_STATE_PIVOT_180:  neopixelWrite(PIN_STATUS_LED, b,  b,  0u); break; /* Giallo */
    case LED_STATE_ESTOP:      neopixelWrite(PIN_STATUS_LED, b,  0u, 0u); break; /* Rosso */
    case LED_STATE_RECOVERY:   neopixelWrite(PIN_STATUS_LED, b,  0u, b ); break; /* Viola */
    default:                   neopixelWrite(PIN_STATUS_LED, 0u, 0u, 0u); break;
  }
}

static uint32_t get_blink_half_period_ms(StatusLedMode mode)
{
  switch (mode)
  {
    case LED_STATE_PIVOT_180: return BLINK_HALF_PIVOT_MS;
    case LED_STATE_ESTOP:     return BLINK_HALF_ESTOP_MS;
    case LED_STATE_RECOVERY:  return BLINK_HALF_RECOVERY_MS;
    default:                  return 0u; /* Fisso */
  }
}

void status_led_init(void)
{
  initialized    = true;
  current_mode   = LED_STATE_BOOT_CALIB;
  blink_on       = true;
  last_toggle_ms = millis();
  write_mode_color(current_mode, true);
}

void status_led_set_mode(StatusLedMode mode)
{
  if (!initialized)
  {
    status_led_init();
  }

  if (mode == current_mode)
  {
    return;
  }

  current_mode   = mode;
  blink_on       = true;
  last_toggle_ms = millis();
  write_mode_color(current_mode, true);
}

void status_led_update(uint32_t now_ms)
{
  if (!initialized)
  {
    return;
  }

  const uint32_t half_period = get_blink_half_period_ms(current_mode);
  if (half_period == 0u)
  {
    return;
  }

  if ((now_ms - last_toggle_ms) >= half_period)
  {
    last_toggle_ms = now_ms;
    blink_on = !blink_on;
    write_mode_color(current_mode, blink_on);
  }
}
