/**
 * @file    input_manager.h
 * @brief   Gestione ADC dei 2 joystick analogici e interrupt dei 3 pulsanti.
 */
#ifndef INPUT_MANAGER_H
#define INPUT_MANAGER_H

#include <stdbool.h>
#include <stdint.h>

/** Stato aggregato di joystick e pulsanti. */
typedef struct
{
  int16_t  j1_x;
  int16_t  j1_y;
  int16_t  j2_x;
  int16_t  j2_y;
  uint16_t j1_x_mv;     /* Letture ADC in mV (utili per calibrazione min/max) */
  uint16_t j1_y_mv;
  uint16_t j2_x_mv;
  uint16_t j2_y_mv;
  uint8_t  sw_state;    /* bit 0: J1_SW, bit 1: J2_SW (1 = premuto) */
  uint8_t  btn_state;   /* bit 0..2: BTN1..BTN3 (1 = premuto) */
  uint8_t  btn_events;  /* bit 0..2: pressioni rilevate via ISR (latched) */
} InputState;

/**
 * Inizializza ADC1, calibra il centro dei joystick e registra gli interrupt
 * sui 3 pulsanti (INPUT_PULLUP, fronte FALLING).
 */
void input_manager_init(void);

/**
 * Legge gli assi analogici (con media, offset e deadzone), gli switch e
 * i pulsanti. Se clear_events e' true, azzera atomicamente btn_events.
 */
void input_manager_read(InputState *out, bool clear_events);

/**
 * Aggiorna il debouncer a stati (pressione + rilascio stabile) sui 3 pulsanti
 * e restituisce la bitmask degli eventi di pressione appena confermati.
 * bit 0: P1 (GPIO10), bit 1: P2 (GPIO11), bit 2: P3 (GPIO12).
 */
uint8_t input_manager_poll_buttons(void);

/**
 * Restituisce lo stato corrente debounced dei 3 pulsanti (1 = premuto stabilmente).
 * bit 0: P1 (GPIO10), bit 1: P2 (GPIO11), bit 2: P3 (GPIO12).
 */
uint8_t input_manager_get_button_state(void);

#endif /* INPUT_MANAGER_H */
