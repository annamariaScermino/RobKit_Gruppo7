/**
 * @file    controller_config.h
 * @brief   Configurazione pinout, parametri ADC/interrupt e peer ESP-NOW.
 *          Il formato dei pacchetti è in espnow_protocol.h.
 */
#ifndef CONTROLLER_CONFIG_H
#define CONTROLLER_CONFIG_H

#include <stdint.h>
#include "espnow_protocol.h"   /* pacchetti, magic, modi, comandi */

/* --------------------------------------------------------------------------
 * Pinout ESP32-S3-DevKitC-1
 * NOTA: I pin ADC2 sono usati dal Wi-Fi/ESP-NOW. Tutti gli assi usano ADC1.
 *       Alimentare i moduli joystick a 3V3 (NON 5V) per non superare 3.3V su ADC.
 * -------------------------------------------------------------------------- */
#define PIN_J1_VRX  1   /* ADC1_CH0 */
#define PIN_J1_VRY  2   /* ADC1_CH1 */
#define PIN_J1_SW   8   /* Digital INPUT_PULLUP (attivo LOW) */

#define PIN_J2_VRX  4   /* ADC1_CH3 */
#define PIN_J2_VRY  5   /* ADC1_CH4 */
#define PIN_J2_SW   9   /* Digital INPUT_PULLUP (attivo LOW) */

#define PIN_BTN_1   10  /* Interrupt FALLING, INPUT_PULLUP (pulsante verso GND) */
#define PIN_BTN_2   11  /* Interrupt FALLING, INPUT_PULLUP (pulsante verso GND) */
#define PIN_BTN_3   12  /* Interrupt FALLING, INPUT_PULLUP (pulsante verso GND) */

/* LED RGB integrato WS2812 sulla ESP32-S3-DevKitC-1:
 * GPIO 48 (v1.0 / molti RYMCU) oppure GPIO 38 (v1.1 / alcune board N8R2).
 * Se il LED on-board non si accende, cambiare PIN_STATUS_LED da 48 a 38. */
#define PIN_STATUS_LED       48
#define STATUS_LED_BRIGHT    40u   /* Luminosita' 0..255 (ben visibile senza abbagliare) */

/* Maschere bit per eventi pulsanti catturati da interrupt */
#define BTN_EVENT_P1         (1u << 0)  /* P1 (GPIO10): cambia modalita' guida (MANUALE <-> AUTOPILOT) */
#define BTN_EVENT_P2         (1u << 1)  /* P2 (GPIO11): inverti modalita' retromarcia */
#define BTN_EVENT_P3         (1u << 2)  /* P3 (GPIO12): frenata di emergenza (priorita' massima) */

/* Parametri ADC (in mV via analogReadMilliVolts) e normalizzazione joystick */
#define ADC_RESOLUTION_BITS  12
#define ADC_SAMPLES          8     /* Campioni mediati per ciascuna lettura */
#define CALIB_SAMPLES        32    /* Campioni all'avvio per lo zero centrale */
#define JOY_DEADZONE_MV      40    /* Zona morta in mV attorno al centro */

/* Estremi calibrati per ciascun asse in mV (misurati: 0..3133 mV, piccolo margine ai bordi) */
#define JOY_J1_X_MIN_MV      10u
#define JOY_J1_X_MAX_MV      3120u
#define JOY_J1_Y_MIN_MV      10u
#define JOY_J1_Y_MAX_MV      3120u
#define JOY_J2_X_MIN_MV      10u
#define JOY_J2_X_MAX_MV      3120u
#define JOY_J2_Y_MIN_MV      10u
#define JOY_J2_Y_MAX_MV      3120u

/* Inversione assi: entrambi i joystick sono ruotati fisicamente di 180 gradi */
#define JOY_J1_X_INVERT      1
#define JOY_J1_Y_INVERT      0
#define JOY_J2_X_INVERT      1
#define JOY_J2_Y_INVERT      1

/* Curva progressiva (Expo) per il joystick velocita' J2:
 * y = (1 - alpha) * x + alpha * x^3  (0.0 = lineare, 0.4 = progressiva bilanciata)
 * Non applicata a J1 per non distorcere l'angolo 360 gradi calcolato con atan2. */
#define JOY_SPEED_EXPO       0.4f

/* Filtro EMA (Exponential Moving Average) sugli assi ADC in mV.
 * Impostare JOY_EMA_ENABLED a 0 per disabilitarlo. */
#define JOY_EMA_ENABLED      1
#define JOY_EMA_ALPHA        0.3f  /* 0.0..1.0: piu' basso = piu' fluido, piu' alto = piu' reattivo */

/* Parametri temporali e debounce pulsanti */
#define BTN_DEBOUNCE_PRESS_MS    35u   /* Stabilita' LOW richiesta per confermare pressione P1/P2 (ms) */
#define BTN_ESTOP_DEBOUNCE_MS    15u   /* Stabilita' LOW rapida per frenata emergenza P3 (ms) */
#define BTN_DEBOUNCE_RELEASE_MS  60u   /* Stabilita' HIGH richiesta prima di riarmare il pulsante (ms) */
#define RECOVERY_HOLD_MS         1000u /* Tempo di pressione continua P1+P2 per recovery da E-STOP (ms) */
#define ROTATE_180_DURATION_MS   1500u /* Durata fase rotazione 180° sul posto (in attesa feedback supervisori) */
#define TX_PERIOD_MS             20u   /* Frequenza invio ESP-NOW: 50 Hz */
#define PRINT_PERIOD_MS          500u  /* Intervallo minimo tra stampe diagnostiche su Serial (2 Hz max) */

/* Configurazione ESP-NOW Unicast */
#define ESPNOW_CHANNEL       0     /* 0 = usa il canale corrente della STA */

/* Ripetizioni invio ESP-NOW per il comando critico di emergenza */
#define ESTOP_TX_RETRIES     3u

/**
 * Indirizzo MAC della scheda ricevente (peer unicast).
 * Sostituire con il MAC reale dell'ESP32 destinatario.
 */
static const uint8_t CONTROLLER_PEER_MAC[6] = { 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF };

#endif /* CONTROLLER_CONFIG_H */
