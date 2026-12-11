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
  int16_t j1_x;
  int16_t j1_y;
  int16_t j2_x;
  int16_t j2_y;
  uint8_t sw_state;    /* bit 0: J1_SW, bit 1: J2_SW (1 = premuto) */
  uint8_t btn_state;   /* bit 0..2: BTN1..BTN3 (1 = premuto) */
  uint8_t btn_events;  /* bit 0..2: pressioni rilevate via ISR (latched) */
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

#endif /* INPUT_MANAGER_H */
