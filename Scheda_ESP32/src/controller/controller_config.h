/**
 * @file    controller_config.h
 * @brief   Configurazione pinout, parametri ADC/interrupt, protocollo e peer ESP-NOW.
 */
#ifndef CONTROLLER_CONFIG_H
#define CONTROLLER_CONFIG_H

#include <stdint.h>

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

#define PIN_BTN_1   10  /* Interrupt FALLING, INPUT_PULLUP */
#define PIN_BTN_2   11  /* Interrupt FALLING, INPUT_PULLUP */
#define PIN_BTN_3   12  /* Interrupt FALLING, INPUT_PULLUP */

/* Parametri ADC e normalizzazione joystick */
#define ADC_RESOLUTION_BITS  12
#define ADC_MAX_VALUE        4095
#define ADC_SAMPLES          8     /* Campioni mediati per ciascuna lettura */
#define CALIB_SAMPLES        32    /* Campioni all'avvio per lo zero centrale */
#define JOY_DEADZONE         60    /* Zona morta in unita' raw ADC attorno al centro */
#define JOY_SCALE_MAX        1000  /* Range normalizzato [-1000, +1000] */

/* Parametri temporali */
#define DEBOUNCE_US          30000LL /* 30 ms in microsecondi per ISR pulsanti */
#define TX_PERIOD_MS         20u     /* Frequenza invio ESP-NOW: 50 Hz */
#define PRINT_PERIOD_MS      1000u   /* Frequenza log diagnostico su Serial */

/* Configurazione ESP-NOW Unicast */
#define ESPNOW_CHANNEL       0     /* 0 = usa il canale corrente della STA */
#define PACKET_MAGIC         0xA5u

/**
 * Indirizzo MAC della scheda ricevente (peer unicast).
 * Sostituire con il MAC reale dell'ESP32 destinatario.
 */
static const uint8_t CONTROLLER_PEER_MAC[6] = { 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF };

/**
 * Pacchetto trasmesso via ESP-NOW ad ogni ciclo TX_PERIOD_MS.
 */
typedef struct __attribute__((packed))
{
  uint8_t  magic;       /* Byte di riconoscimento: PACKET_MAGIC */
  uint16_t seq;         /* Numero di sequenza progressivo */
  int16_t  j1_x;        /* Joystick 1 X: -1000 .. +1000 */
  int16_t  j1_y;        /* Joystick 1 Y: -1000 .. +1000 */
  int16_t  j2_x;        /* Joystick 2 X: -1000 .. +1000 */
  int16_t  j2_y;        /* Joystick 2 Y: -1000 .. +1000 */
  uint8_t  sw_state;    /* bit 0: J1_SW premuto, bit 1: J2_SW premuto */
  uint8_t  btn_state;   /* bit 0..2: stato istantaneo BTN1..BTN3 */
  uint8_t  btn_events;  /* bit 0..2: eventi pressione catturati da interrupt */
} ControllerPacket;

#endif /* CONTROLLER_CONFIG_H */
