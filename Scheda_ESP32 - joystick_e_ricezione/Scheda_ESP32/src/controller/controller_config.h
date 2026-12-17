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
#define JOY_SCALE_MAX        500   /* Range normalizzato [-500, +500] */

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
#define JOY_J1_Y_INVERT      1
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

/* Ripetizioni invio ESP-NOW per il comando critico di emergenza */
#define ESTOP_TX_RETRIES     3u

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
 * Indirizzo MAC della scheda ricevente (peer unicast).
 * Sostituire con il MAC reale dell'ESP32 destinatario.
 */
static const uint8_t CONTROLLER_PEER_MAC[6] = { 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF };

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

#endif /* CONTROLLER_CONFIG_H */
