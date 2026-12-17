/**
 * @file    status_led.h
 * @brief   Gestione non bloccante del LED RGB integrato (WS2812) per segnalare
 *          gli stati operativi del controller ESP32-S3.
 */
#ifndef STATUS_LED_H
#define STATUS_LED_H

#include <stdint.h>

typedef enum
{
  LED_STATE_BOOT_CALIB = 0u, /* Bianco fisso: avvio e calibrazione centri joystick */
  LED_STATE_RUN_DIRECT = 1u, /* Verde fisso: guida attiva (retromarcia diretta) */
  LED_STATE_RUN_ROT180 = 2u, /* Blu fisso: guida attiva (modalita' retro 180°) */
  LED_STATE_PIVOT_180  = 3u, /* Giallo lampeggiante: rotazione 180° sul posto in corso */
  LED_STATE_ESTOP      = 4u, /* Rosso lampeggiante veloce: frenata di emergenza (P3) */
  LED_STATE_RECOVERY   = 5u  /* Viola lampeggiante: riarmo E-STOP in corso (P1 + P2) */
} StatusLedMode;

/** Inizializza il LED RGB integrato in stato bianco fisso (avvio/calibrazione). */
void status_led_init(void);

/** Imposta lo stato visivo desiderato (aggiorna subito il LED se lo stato cambia). */
void status_led_set_mode(StatusLedMode mode);

/** Aggiorna il lampeggio in modo non bloccante (chiamare in loop()). */
void status_led_update(uint32_t now_ms);

#endif /* STATUS_LED_H */
