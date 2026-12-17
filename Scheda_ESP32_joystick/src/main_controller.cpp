/**
 * @file    main_controller.cpp
 * @brief   Entry point del controller ESP32-S3: campiona 2 joystick + 3 pulsanti
 *          con debounce hardware/stati, FSM di sicurezza/recovery E-STOP,
 *          doppia modalita' di retromarcia (diretta / rotazione 180°) e invio ESP-NOW.
 */
#include <Arduino.h>
#include <math.h>

#include "controller_config.h"
#include "input_manager.h"
#include "espnow_comm.h"
#include "status_led.h"

/* FSM di sicurezza e recovery del controller */
typedef enum
{
  CTRL_STATE_RUN           = 0u, /* Guida attiva */
  CTRL_STATE_ESTOP         = 1u, /* Frenata di emergenza attiva (P3) */
  CTRL_STATE_RECOVERY_HOLD = 2u  /* P1 + P2 tenuti premuti per riarmo sicuro */
} CtrlState;

/* Sotto-stati della retromarcia con rotazione su se stesso di 180° */
typedef enum
{
  REV180_IDLE     = 0u,
  REV180_ROTATING = 1u, /* Rotazione 180° sul posto in corso */
  REV180_DRIVING  = 2u  /* Rotazione completata: avanza in direzione retromarcia con J2 indietro */
} Rev180Phase;

static uint16_t    pkt_seq            = 0u;
static uint16_t    cmd_seq            = 0u;
static uint32_t    last_tx_ms         = 0u;
static uint32_t    last_print_ms      = 0u;
static bool        espnow_ready       = false;
static uint8_t     pending_pkt_events = 0u;

static CtrlState   ctrl_state         = CTRL_STATE_RUN;
static uint32_t    recovery_start_ms  = 0u;
static bool        recovery_warned    = false;

static DriveMode   drive_mode         = DRIVE_MODE_MANUAL;
static ReverseMode reverse_mode       = REV_MODE_DIRECT;
static Rev180Phase rev180_phase       = REV180_IDLE;
static uint32_t    rev180_start_ms    = 0u;

static InputState  last_input         = {};
static int16_t     vel                = 0;
static int16_t     sterzo             = 0;

/* Stato precedente stampato sul Serial Monitor (per evitare stampe ripetute identiche) */
static const char *prev_speed_desc    = nullptr;
static const char *prev_steer_dir     = nullptr;
static const char *prev_steer_int     = nullptr;
static const char *prev_mode_desc     = nullptr;
static const char *prev_drive_desc    = nullptr;
static uint8_t     prev_btn_state     = 0xFFu;

static void reset_log_cache(void)
{
  prev_speed_desc = nullptr;
  prev_steer_dir  = nullptr;
  prev_steer_int  = nullptr;
  prev_mode_desc  = nullptr;
  prev_drive_desc = nullptr;
  prev_btn_state  = 0xFFu;
}

/**
 * Restituisce una descrizione leggibile della velocita' [-JOY_SCALE_MAX, +JOY_SCALE_MAX]
 * tenendo conto della modalita' di retromarcia attiva.
 */
static const char *describe_speed(int16_t v, ReverseMode mode, Rev180Phase phase)
{
  if (v == 0)
  {
    return "FERMO";
  }

  const int16_t av = (v > 0) ? v : (int16_t)(-v);
  if (v > 0)
  {
    if (av <= 125) { return "VAI AVANTI PIANO"; }
    if (av <= 275) { return "VAI AVANTI MEDIO"; }
    if (av <= 420) { return "VAI AVANTI VELOCE"; }
    return "VAI AVANTI VELOCISSIMO";
  }

  /* v < 0: joystick velocita' tirato indietro */
  if (mode == REV_MODE_ROTATE_180)
  {
    if (phase == REV180_ROTATING)
    {
      return "ROTAZIONE 180 SUL POSTO";
    }
    if (av <= 125) { return "RETRO (180) PIANO"; }
    if (av <= 275) { return "RETRO (180) MEDIO"; }
    if (av <= 420) { return "RETRO (180) VELOCE"; }
    return "RETRO (180) VELOCISSIMO";
  }

  if (av <= 125) { return "VAI INDIETRO PIANO"; }
  if (av <= 275) { return "VAI INDIETRO MEDIO"; }
  if (av <= 420) { return "VAI INDIETRO VELOCE"; }
  return "VAI INDIETRO VELOCISSIMO";
}

/**
 * Determina direzione e intensita' leggibili della sterzata da J1 e angolo [0..359].
 */
static void classify_steering(int16_t j1_x, int16_t j1_y, int16_t angle_deg,
                              const char **out_dir, const char **out_intensity)
{
  if (j1_x == 0 && j1_y == 0)
  {
    *out_dir       = "DRITTO";
    *out_intensity = "";
    return;
  }

  const char *dir = "AVANTI";
  if (angle_deg >= 23 && angle_deg < 68)        { dir = "AVANTI-SINISTRA"; }
  else if (angle_deg >= 68 && angle_deg < 113)  { dir = "SINISTRA"; }
  else if (angle_deg >= 113 && angle_deg < 158) { dir = "INDIETRO-SINISTRA"; }
  else if (angle_deg >= 158 && angle_deg < 203) { dir = "INDIETRO"; }
  else if (angle_deg >= 203 && angle_deg < 248) { dir = "INDIETRO-DESTRA"; }
  else if (angle_deg >= 248 && angle_deg < 293) { dir = "DESTRA"; }
  else if (angle_deg >= 293 && angle_deg < 338) { dir = "AVANTI-DESTRA"; }

  const double mag = hypot((double)j1_x, (double)j1_y);
  const char *intensity = "MASSIMA";
  if (mag <= 150.0)      { intensity = "LEGGERA"; }
  else if (mag <= 300.0) { intensity = "MEDIA"; }
  else if (mag <= 430.0) { intensity = "DECISA"; }

  *out_dir       = dir;
  *out_intensity = intensity;
}

/**
 * Invia un comando ad evento verso i 2 supervisori (H7 + G4) via ESP-NOW.
 */
static void send_supervisor_cmd(SupervisorCmdId cmd_id, uint8_t priority,
                                uint8_t arg, uint8_t retries)
{
  if (!espnow_ready)
  {
    return;
  }

  SupervisorCmdPacket cmd;
  cmd.magic    = CMD_PACKET_MAGIC;
  cmd.seq      = cmd_seq++;
  cmd.target   = SUP_TARGET_ALL;
  cmd.priority = priority;
  cmd.cmd      = (uint8_t)cmd_id;
  cmd.arg      = arg;

  for (uint8_t i = 0u; i < retries; i++)
  {
    espnow_comm_send_cmd(&cmd);
  }
}

/**
 * Gestisce immediatamente gli eventi debounced dei 3 pulsanti in ordine di priorita':
 *   1. P3 (GPIO12) - ALTISSIMA PRIORITA': frenata di emergenza (entra in CTRL_STATE_ESTOP)
 *   2. P2 (GPIO11) - ALTA PRIORITA': cambia modalita' retromarcia (DIRETTA <-> ROTAZIONE 180°)
 *   3. P1 (GPIO10) - PRIORITA' NORMALE: cambia modalita' guida (MANUALE <-> AUTOPILOT)
 */
static void handle_button_events(uint8_t ev)
{
  pending_pkt_events |= ev;

  /* 1. P3 (GPIO12) — priorita' massima: interrompe e sovrascrive qualsiasi stato */
  if ((ev & BTN_EVENT_P3) != 0u)
  {
    const bool already_estop = (ctrl_state != CTRL_STATE_RUN);
    ctrl_state      = CTRL_STATE_ESTOP;
    drive_mode      = DRIVE_MODE_MANUAL;
    rev180_phase    = REV180_IDLE;
    recovery_warned = false;
    vel             = 0;

    send_supervisor_cmd(SUP_CMD_EMERGENCY_STOP, CMD_PRIO_CRITICAL, 1u, ESTOP_TX_RETRIES);
    if (!already_estop)
    {
      Serial.println("[!!! INTERRUPT P3 (GPIO12) - PRIORITA' MASSIMA !!!] FRENATA DI EMERGENZA -> comando STOP inviato ai 2 supervisori (H7 + G4)");
      Serial.println("[E-STOP] Guida bloccata. Per RECOVERY: rilascia P3, lascia J2 al centro e tieni premuti P1 + P2 per 1s.");
    }
    return;
  }

  /* In E-STOP / RECOVERY_HOLD gli eventi singoli P1 e P2 sono gestiti dalla FSM di recovery */
  if (ctrl_state != CTRL_STATE_RUN)
  {
    return;
  }

  /* 2. P2 (GPIO11) — cambia modalita' di retromarcia (diretta <-> rotazione 180° + retro) */
  if ((ev & BTN_EVENT_P2) != 0u)
  {
    reverse_mode = (reverse_mode == REV_MODE_DIRECT) ? REV_MODE_ROTATE_180 : REV_MODE_DIRECT;
    rev180_phase = REV180_IDLE;
    send_supervisor_cmd(SUP_CMD_SET_REVERSE_MODE, CMD_PRIO_HIGH, (uint8_t)reverse_mode, 1u);

    if (reverse_mode == REV_MODE_ROTATE_180)
    {
      Serial.println("[INTERRUPT P2 (GPIO11)] Modalita' retromarcia -> ROTAZIONE 180 + RETRO (comando inviato ai 2 supervisori H7 + G4)");
    }
    else
    {
      Serial.println("[INTERRUPT P2 (GPIO11)] Modalita' retromarcia -> DIRETTA / DEFAULT (comando inviato ai 2 supervisori H7 + G4)");
    }
    reset_log_cache();
  }

  /* 3. P1 (GPIO10) — cambia modalita' di guida (MANUALE [default] <-> AUTOPILOT) */
  if ((ev & BTN_EVENT_P1) != 0u)
  {
    drive_mode = (drive_mode == DRIVE_MODE_MANUAL) ? DRIVE_MODE_AUTOPILOT : DRIVE_MODE_MANUAL;
    if (drive_mode == DRIVE_MODE_AUTOPILOT)
    {
      rev180_phase = REV180_IDLE;
    }
    send_supervisor_cmd(SUP_CMD_SET_DRIVE_MODE, CMD_PRIO_NORMAL, (uint8_t)drive_mode, 1u);

    if (drive_mode == DRIVE_MODE_AUTOPILOT)
    {
      Serial.println("[INTERRUPT P1 (GPIO10)] Modalita' guida -> AUTOPILOT (comando inviato ai 2 supervisori H7 + G4)");
    }
    else
    {
      Serial.println("[INTERRUPT P1 (GPIO10)] Modalita' guida -> MANUALE / DEFAULT (comando inviato ai 2 supervisori H7 + G4)");
    }
    reset_log_cache();
  }
}

/**
 * FSM di recovery da CTRL_STATE_ESTOP:
 * Richiede P3 rilasciato, joystick J2 al centro (j2_x == 0) e P1 + P2 tenuti premuti
 * continuamente per RECOVERY_HOLD_MS (1000 ms).
 */
static void update_recovery_fsm(uint32_t now_ms)
{
  if (ctrl_state == CTRL_STATE_RUN)
  {
    return;
  }

  const uint8_t btn_now   = input_manager_get_button_state();
  const bool p1_p2_held   = ((btn_now & (BTN_EVENT_P1 | BTN_EVENT_P2)) == (BTN_EVENT_P1 | BTN_EVENT_P2));
  const bool p3_held      = ((btn_now & BTN_EVENT_P3) != 0u);
  const bool joy_centered = (last_input.j2_x == 0);

  switch (ctrl_state)
  {
    case CTRL_STATE_ESTOP:
      if (p1_p2_held)
      {
        if (p3_held || !joy_centered)
        {
          if (!recovery_warned)
          {
            recovery_warned = true;
            Serial.println("[RECOVERY] Impossibile riarmare: rilascia P3 e riporta il joystick velocita' (J2) al centro.");
          }
        }
        else
        {
          ctrl_state        = CTRL_STATE_RECOVERY_HOLD;
          recovery_start_ms = now_ms;
          recovery_warned   = false;
          Serial.println("[RECOVERY] P1 + P2 tenuti premuti: mantieni 1 secondo per completare il riarmo...");
        }
      }
      else
      {
        recovery_warned = false;
      }
      break;

    case CTRL_STATE_RECOVERY_HOLD:
      if (!p1_p2_held || p3_held || !joy_centered)
      {
        ctrl_state = CTRL_STATE_ESTOP;
        Serial.println("[RECOVERY] Riarmo annullato (rilasciato prima di 1s o condizioni non sicure).");
      }
      else if ((now_ms - recovery_start_ms) >= RECOVERY_HOLD_MS)
      {
        ctrl_state   = CTRL_STATE_RUN;
        rev180_phase = REV180_IDLE;
        send_supervisor_cmd(SUP_CMD_ESTOP_RECOVERY, CMD_PRIO_HIGH, 0u, 1u);
        Serial.println("[RECOVERY] Riarmo completato! Comando RECOVERY inviato ai 2 supervisori (H7 + G4). Guida riabilitata.");
        reset_log_cache();
      }
      break;

    case CTRL_STATE_RUN:
    default:
      break;
  }
}

/**
 * Aggiorna la sequenza della retromarcia con rotazione 180° sul posto:
 * quando reverse_mode == REV_MODE_ROTATE_180 e il joystick J2 viene tirato indietro (vel < 0),
 * prima comanda la rotazione di 180° su se stesso, poi abilita la marcia in quella direzione.
 */
static void update_reverse_180_fsm(uint32_t now_ms)
{
  if ((ctrl_state != CTRL_STATE_RUN) ||
      (drive_mode != DRIVE_MODE_MANUAL) ||
      (reverse_mode != REV_MODE_ROTATE_180))
  {
    rev180_phase = REV180_IDLE;
    return;
  }

  if (vel < 0)
  {
    if (rev180_phase == REV180_IDLE)
    {
      rev180_phase    = REV180_ROTATING;
      rev180_start_ms = now_ms;
      send_supervisor_cmd(SUP_CMD_ROTATE_180, CMD_PRIO_HIGH, 180u, 1u);
      Serial.println("[RETRO 180] Rotazione su se stesso di 180 deg in corso (comando inviato ai 2 supervisori H7 + G4)...");
      reset_log_cache();
    }
    else if ((rev180_phase == REV180_ROTATING) &&
             ((now_ms - rev180_start_ms) >= ROTATE_180_DURATION_MS))
    {
      rev180_phase = REV180_DRIVING;
      Serial.println("[RETRO 180] Rotazione 180 deg completata -> guida nella direzione di retromarcia attiva");
      reset_log_cache();
    }
  }
  else
  {
    rev180_phase = REV180_IDLE;
  }
}

static StatusLedMode compute_led_mode(void)
{
  if (ctrl_state == CTRL_STATE_ESTOP)
  {
    return LED_STATE_ESTOP;
  }
  if (ctrl_state == CTRL_STATE_RECOVERY_HOLD)
  {
    return LED_STATE_RECOVERY;
  }
  if ((reverse_mode == REV_MODE_ROTATE_180) && (rev180_phase == REV180_ROTATING))
  {
    return LED_STATE_PIVOT_180;
  }
  if (reverse_mode == REV_MODE_ROTATE_180)
  {
    return LED_STATE_RUN_ROT180;
  }
  return LED_STATE_RUN_DIRECT;
}

void setup()
{
  /* Accende subito il LED bianco fisso durante avvio e calibrazione centri */
  status_led_init();

  Serial.begin(115200);
  delay(200);

  Serial.println("\n=== Controller ESP-NOW (ESP32-S3) ===");
  input_manager_init();
  espnow_ready = espnow_comm_init(CONTROLLER_PEER_MAC);

  /* Breve pausa per rendere ben visibile lo stato bianco di avvio/calibrazione */
  delay(300);

  last_tx_ms    = millis();
  last_print_ms = millis();
  status_led_set_mode(compute_led_mode());
}

void loop()
{
  const uint32_t now = millis();

  /* 1. Debounce + gestione immediata pulsanti ad ogni ciclo di loop */
  const uint8_t btn_ev = input_manager_poll_buttons();
  if (btn_ev != 0u)
  {
    handle_button_events(btn_ev);
  }

  /* 2. FSM di recovery da frenata di emergenza (P1 + P2 tenuti 1s) */
  update_recovery_fsm(now);

  /* 3. Aggiornamento immediato e non bloccante del LED RGB di stato */
  status_led_set_mode(compute_led_mode());
  status_led_update(now);

  /* 3. Campionamento joystick e trasmissione ESP-NOW a 50 Hz */
  if ((now - last_tx_ms) >= TX_PERIOD_MS)
  {
    last_tx_ms = now;

    input_manager_read(&last_input, false);

    /* J2 asse X per la velocita' (non invertito: avanti > 0, indietro < 0) */
    vel = (ctrl_state == CTRL_STATE_RUN) ? last_input.j2_x : 0;

    /* Aggiorna eventuale sequenza rotazione 180° + retromarcia */
    update_reverse_180_fsm(now);

    /* J1 mappato su 360 gradi [0, 359] per lo sterzo */
    if (last_input.j1_x == 0 && last_input.j1_y == 0)
    {
      sterzo = 0;
    }
    else
    {
      double angle = atan2((double)last_input.j1_y, (double)last_input.j1_x) * (180.0 / M_PI);
      if (angle < 0.0)
      {
        angle += 360.0;
      }
      sterzo = (int16_t)lround(angle);
      if (sterzo >= 360)
      {
        sterzo = 0;
      }
    }

    if (espnow_ready)
    {
      uint8_t mode_flags = 0u;
      if (reverse_mode == REV_MODE_ROTATE_180) { mode_flags |= MODE_FLAG_REV_ROT180; }
      if (ctrl_state != CTRL_STATE_RUN)        { mode_flags |= MODE_FLAG_ESTOP; }
      if (rev180_phase == REV180_ROTATING)     { mode_flags |= MODE_FLAG_PIVOT_180; }
      if (drive_mode == DRIVE_MODE_AUTOPILOT)  { mode_flags |= MODE_FLAG_AUTOPILOT; }

      const bool hold_drive = (ctrl_state != CTRL_STATE_RUN) || (rev180_phase == REV180_ROTATING);

      ControllerPacket pkt;
      pkt.magic      = PACKET_MAGIC;
      pkt.seq        = pkt_seq++;
      pkt.j1_x       = last_input.j1_x;
      pkt.j1_y       = last_input.j1_y;
      pkt.j2_x       = hold_drive ? 0 : vel;
      pkt.j2_y       = hold_drive ? 0 : last_input.j2_y;
      pkt.sw_state   = last_input.sw_state;
      pkt.btn_state  = last_input.btn_state;
      pkt.btn_events = pending_pkt_events;
      pkt.mode_flags = mode_flags;

      if (espnow_comm_send(&pkt))
      {
        pending_pkt_events = 0u;
      }
    }
  }

  /* 4. Stampa diagnostica solo al cambio stato (max 2 Hz, silenziosa in E-STOP) */
  if ((now - last_print_ms) >= PRINT_PERIOD_MS)
  {
    last_print_ms = now;

    if (ctrl_state != CTRL_STATE_RUN)
    {
      return;
    }

    const char *speed_desc = describe_speed(vel, reverse_mode, rev180_phase);
    const char *steer_dir  = nullptr;
    const char *steer_int  = nullptr;
    classify_steering(last_input.j1_x, last_input.j1_y, sterzo, &steer_dir, &steer_int);
    const char *mode_desc  = (reverse_mode == REV_MODE_ROTATE_180) ? "ROT180" : "DIRETTA";
    const char *drive_desc = (drive_mode == DRIVE_MODE_AUTOPILOT) ? "AUTOPILOT" : "MANUALE";

    if ((speed_desc == prev_speed_desc) &&
        (steer_dir  == prev_steer_dir)  &&
        (steer_int  == prev_steer_int)  &&
        (mode_desc  == prev_mode_desc)  &&
        (drive_desc == prev_drive_desc) &&
        (last_input.btn_state == prev_btn_state))
    {
      return;
    }

    prev_speed_desc = speed_desc;
    prev_steer_dir  = steer_dir;
    prev_steer_int  = steer_int;
    prev_mode_desc  = mode_desc;
    prev_drive_desc = drive_desc;
    prev_btn_state  = last_input.btn_state;

    char steer_desc[48];
    if (steer_int[0] == '\0')
    {
      snprintf(steer_desc, sizeof(steer_desc), "%s", steer_dir);
    }
    else
    {
      snprintf(steer_desc, sizeof(steer_desc), "STERZA %s %s (%3d deg)",
               steer_dir, steer_int, (int)sterzo);
    }

    EspNowStats st = espnow_comm_get_stats();
    Serial.printf("%-24s (vel=%4d) | %-38s | GUIDA=%-9s RETRO=%-7s BTN=0x%02X | TX ok=%lu ack=%d\n",
                  speed_desc,
                  vel,
                  steer_desc,
                  drive_desc,
                  mode_desc,
                  last_input.btn_state,
                  (unsigned long)st.tx_ok,
                  st.last_ack_ok ? 1 : 0);
  }
}
