/**
 * @file    espnow_protocol.h
 * @brief   Pacchetti ESP-NOW tra radiocomando (Scheda_ESP32_joystick) e ESP32
 *          del rover (Scheda_ESP32_rover). Stesso file nei due progetti: se si
 *          cambia qui va copiato uguale nell'altro (lo controlla
 *          Scheda_G4/Tests/run_tests.sh).
 */
#ifndef ESPNOW_PROTOCOL_H
#define ESPNOW_PROTOCOL_H

#include <stdint.h>

/* Scala degli assi nei pacchetti */
#define JOY_SCALE_MAX        500   /* Range normalizzato [-500, +500] */

/* Riconoscimento dei pacchetti */
#define PACKET_MAGIC         0xA5u
#define CMD_PACKET_MAGIC     0xE5u /* Pacchetto comandi ad evento verso i 2 supervisori */

/* Bitmask dei 2 supervisori al di la' della rete (H7 e G4) */
#define SUP_TARGET_H7        (1u << 0)
#define SUP_TARGET_G4        (1u << 1)
#define SUP_TARGET_ALL       (SUP_TARGET_H7 | SUP_TARGET_G4)

/* Priorita' dei comandi verso i supervisori */
#define CMD_PRIO_NORMAL      0u
#define CMD_PRIO_HIGH        1u
#define CMD_PRIO_CRITICAL    255u  /* Altissima priorita': frenata di emergenza (P3) */

/* Flag di modalita' inclusi anche nei pacchetti periodici */
#define MODE_FLAG_REV_ROT180 (1u << 0) /* Modalita' retro con rotazione 180° sul posto */
#define MODE_FLAG_ESTOP      (1u << 1) /* Frenata di emergenza attiva */
#define MODE_FLAG_PIVOT_180  (1u << 2) /* Rotazione su se stesso di 180° attualmente in corso */
#define MODE_FLAG_AUTOPILOT  (1u << 3) /* Modalita' guida: 0 = MANUALE (default), 1 = AUTOPILOT */

/* Modalita' di retromarcia selezionabili con P2 */
typedef enum
{
  REV_MODE_DIRECT     = 0u, /* Default: joystick indietro -> retromarcia diretta */
  REV_MODE_ROTATE_180 = 1u  /* P2 attivo: joystick indietro -> gira 180° su se stesso poi avanza in quella direzione */
} ReverseMode;

/* Modalita' di guida selezionabili con P1 */
typedef enum
{
  DRIVE_MODE_MANUAL    = 0u, /* Default: guida manuale tramite joystick */
  DRIVE_MODE_AUTOPILOT = 1u  /* P1 attivo: guida autonoma (autopilot) */
} DriveMode;

/* Codici comando imposti ai 2 supervisori dai 3 pulsanti */
typedef enum
{
  SUP_CMD_NONE             = 0x00u,
  SUP_CMD_SET_DRIVE_MODE   = 0x01u, /* P1 (GPIO10): imposta modalita' guida (arg: DriveMode) */
  SUP_CMD_SET_REVERSE_MODE = 0x02u, /* P2 (GPIO11): imposta modalita' retromarcia (arg: ReverseMode) */
  SUP_CMD_ESTOP_RECOVERY   = 0x03u, /* Recovery da E-STOP completata (P1 + P2 tenuti 1s) */
  SUP_CMD_ROTATE_180       = 0x04u, /* Richiesta rotazione su se stesso di 180° prima della retromarcia */
  SUP_CMD_EMERGENCY_STOP   = 0xFFu  /* P3 (GPIO12): frenata di emergenza */
} SupervisorCmdId;

/**
 * Pacchetto periodico trasmesso via ESP-NOW ad ogni ciclo TX_PERIOD_MS.
 */
typedef struct __attribute__((packed))
{
  uint8_t  magic;       /* Byte di riconoscimento: PACKET_MAGIC (0xA5) */
  uint16_t seq;         /* Numero di sequenza progressivo */
  int16_t  j1_x;        /* Joystick 1 X: -JOY_SCALE_MAX .. +JOY_SCALE_MAX */
  int16_t  j1_y;        /* Joystick 1 Y: -JOY_SCALE_MAX .. +JOY_SCALE_MAX */
  int16_t  j2_x;        /* Joystick 2 X: -JOY_SCALE_MAX .. +JOY_SCALE_MAX */
  int16_t  j2_y;        /* Joystick 2 Y: -JOY_SCALE_MAX .. +JOY_SCALE_MAX */
  uint8_t  sw_state;    /* bit 0: J1_SW premuto, bit 1: J2_SW premuto */
  uint8_t  btn_state;   /* bit 0..2: stato debounced BTN1..BTN3 (attivo LOW) */
  uint8_t  btn_events;  /* bit 0..2: eventi pressione confermati */
  uint8_t  mode_flags;  /* bit 0: REV_ROT180, bit 1: ESTOP, bit 2: PIVOT_180, bit 3: AUTOPILOT */
} ControllerPacket;

/**
 * Pacchetto comando immediato generato da interrupt pulsante per i 2 supervisori.
 */
typedef struct __attribute__((packed))
{
  uint8_t  magic;       /* Byte di riconoscimento: CMD_PACKET_MAGIC (0xE5) */
  uint16_t seq;         /* Numero di sequenza comandi */
  uint8_t  target;      /* Supervisori destinatari: SUP_TARGET_ALL (H7 + G4) */
  uint8_t  priority;    /* CMD_PRIO_NORMAL / CMD_PRIO_HIGH / CMD_PRIO_CRITICAL */
  uint8_t  cmd;         /* SupervisorCmdId */
  uint8_t  arg;         /* Argomento del comando (es. stato retromarcia 0/1) */
} SupervisorCmdPacket;

#endif /* ESPNOW_PROTOCOL_H */
