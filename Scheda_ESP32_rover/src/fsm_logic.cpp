/**
 * @file    fsm_logic.cpp
 * @brief   ESP32-S3 del rover: nodo CAN (TWAI) e ricevitore ESP-NOW del radiocomando.
 *
 * - CAN_PAIR_TEST_MODE == 1: modalità test a coppie (H7 <-> ESP32_rover).
 *   Invia 0x040 ogni 500 ms senza richiedere il radiocomando ESP-NOW,
 *   riceve 0x020 e 0x030 (con verifica CRC-8) da H7 e stampa una singola
 *   riga sintetica ogni secondo sulla seriale USB (115200 baud).
 * - CAN_PAIR_TEST_MODE == 0: firmware operativo del rover (ESP-NOW -> 0x040
 *   ogni 20 ms + invio immediato su evento pulsante, diagnostica bus).
 */
#include <Arduino.h>
#include "driver/twai.h"
#include "can_comm.h"
#include "fsm_logic.h"

#if !CAN_PAIR_TEST_MODE
#include <WiFi.h>
#include <esp_now.h>
#include "remote_rx.h"
#endif

#define CAN_TX_PIN 4
#define CAN_RX_PIN 5

#if CAN_PAIR_TEST_MODE
#define PAIR_TX_PERIOD_MS    500u
#else
#define REMOTE_PERIOD_MS     20u    /* periodo del frame 0x040 */
#endif
#define STATS_PERIOD_MS      1000u

<<<<<<< Updated upstream
/* Contatori del test di comunicazione */
static CanSeqTrack stop_frame, hb_h7, hb_g4, motor_cmd, motor_st;
static CanRemoteCmd   last_remote_tx;
static CanMotorCmd    last_motor_cmd;
static CanMotorStatus last_motor_st;
static uint32_t can_tx_ok, can_tx_fail, bus_off;

static uint8_t  remote_seq;
static uint32_t last_remote_ms, last_print_ms;
=======
/* Contatori comuni CAN */
static uint32_t can_tx_ok, can_tx_fail, can_crc_err, bus_off;
static uint8_t  remote_seq;
static uint32_t last_remote_ms, last_print_ms;

#if CAN_PAIR_TEST_MODE
static uint32_t h7_rx_count;
static uint8_t  h7_last_seq;
static uint8_t  last_tx_queued;
static uint32_t prev_tx_failed;
#else
static CanSeqTrack stop_frame, hb_h7, hb_g4, motor_cmd, motor_st;
static CanRemoteCmd   last_remote_tx;
static CanMotorCmd    last_motor_cmd;
static CanMotorStatus last_motor_st;
>>>>>>> Stashed changes

/* Stato del radiocomando: lo scrive la callback del Wi-Fi, lo legge il loop. */
static portMUX_TYPE       rx_mux = portMUX_INITIALIZER_UNLOCKED;
static RemoteRx           rx;
static volatile uint8_t   rx_send_now;  /* comando arrivato: 0x040 subito */
static volatile uint32_t  espnow_rx;
static uint8_t            espnow_ready;

static void on_espnow_rx(const uint8_t *data, int len)
{
  int r;
  uint32_t now = millis();

  portENTER_CRITICAL(&rx_mux);
  r = remote_rx_feed(&rx, data, len, now);
  if (r > 0)
  {
    rx_send_now = 1u;
  }
  portEXIT_CRITICAL(&rx_mux);
  if (r >= 0)
  {
    espnow_rx++;
  }
}

#if defined(ESP_ARDUINO_VERSION_MAJOR) && (ESP_ARDUINO_VERSION_MAJOR >= 3)
static void espnow_rx_cb(const esp_now_recv_info_t *info, const uint8_t *data, int len)
{
  (void)info;
  on_espnow_rx(data, len);
}
#else
static void espnow_rx_cb(const uint8_t *mac, const uint8_t *data, int len)
{
  (void)mac;
  on_espnow_rx(data, len);
}
#endif

static void espnow_start(void)
{
  WiFi.mode(WIFI_STA);
  WiFi.disconnect();
  Serial.print("[ESP-NOW] MAC del rover (da mettere nel radiocomando): ");
  Serial.println(WiFi.macAddress());

  espnow_ready = ((esp_now_init() == ESP_OK) &&
                  (esp_now_register_recv_cb(espnow_rx_cb) == ESP_OK)) ? 1u : 0u;
  if (espnow_ready == 0u)
  {
    Serial.println("[ESP-NOW] Errore avvio: 0x040 partirà con LINK_OK a 0");
  }
}
#endif

static void send_remote(uint32_t now)
{
  CanRemoteCmd r = {};
  twai_message_t m = {};

#if CAN_PAIR_TEST_MODE
  (void)now;
  m.identifier = CAN_ID_REMOTE_CMD;
  m.data_length_code = CAN_COMM_DLC;
  can_comm_pack_remote(m.data, &r, remote_seq++);
  if (twai_transmit(&m, 0) == ESP_OK)
  {
    can_tx_ok++;
    last_tx_queued = 1u;
  }
  else
  {
    can_tx_fail++;
    last_tx_queued = 0u;
  }
#else
  portENTER_CRITICAL(&rx_mux);
  remote_rx_to_can(&rx, now, &r);
  rx_send_now = 0u;
  portEXIT_CRITICAL(&rx_mux);
  last_remote_tx = r;

  m.identifier = CAN_ID_REMOTE_CMD;
  m.data_length_code = CAN_COMM_DLC;
  can_comm_pack_remote(m.data, &r, remote_seq++);   /* seq avanza anche se l'invio fallisce */
  if (twai_transmit(&m, 0) == ESP_OK)
  {
    can_tx_ok++;
  }
  else
  {
    portENTER_CRITICAL(&rx_mux);
    remote_rx_tx_failed(&rx, &r);   /* le pressioni non si perdono */
    portEXIT_CRITICAL(&rx_mux);
    can_tx_fail++;
  }
#endif
}

static void can_receive(void)
{
  twai_message_t m;

  while (twai_receive(&m, 0) == ESP_OK)
  {
    if (m.extd || m.rtr || m.data_length_code != CAN_COMM_DLC)
    {
      continue;
    }
    switch (m.identifier)
    {
<<<<<<< HEAD
<<<<<<< Updated upstream
      case CAN_ID_HB_H7:        can_seq_update(&hb_h7, can_comm_seq(m.data)); break;
      case CAN_ID_HB_G4:        can_seq_update(&hb_g4, can_comm_seq(m.data)); break;
      case CAN_ID_MOTOR_CMD:    can_seq_update(&motor_cmd, can_comm_seq(m.data)); break;
      case CAN_ID_MOTOR_STATUS: can_seq_update(&motor_st, can_comm_seq(m.data)); break;
      default: break;
=======
      case CAN_ID_HB_H7:
#if CAN_PAIR_TEST_MODE
        h7_rx_count++;
        h7_last_seq = can_comm_seq(m.data);
#else
        can_seq_update(&hb_h7, can_comm_seq(m.data));
#endif
        break;
      case CAN_ID_MOTOR_CMD:
        if (can_comm_crc_ok(CAN_ID_MOTOR_CMD, m.data) == 0u)
        {
          can_crc_err++;
          break;
        }
#if CAN_PAIR_TEST_MODE
        h7_rx_count++;
        h7_last_seq = can_comm_seq(m.data);
#else
        can_seq_update(&motor_cmd, can_comm_seq(m.data));
        can_comm_unpack_motor_cmd(m.data, &last_motor_cmd);
#endif
        break;
#if !CAN_PAIR_TEST_MODE
      case CAN_ID_STOP:
        can_seq_update(&stop_frame, can_comm_seq(m.data));
        break;
      case CAN_ID_HB_G4:
        can_seq_update(&hb_g4, can_comm_seq(m.data));
        break;
=======
      case CAN_ID_STOP:
        can_seq_update(&stop_frame, can_comm_seq(m.data));
        break;
      case CAN_ID_HB_H7:
        can_seq_update(&hb_h7, can_comm_seq(m.data));
        break;
      case CAN_ID_HB_G4:
        can_seq_update(&hb_g4, can_comm_seq(m.data));
        break;
      case CAN_ID_MOTOR_CMD:
        can_seq_update(&motor_cmd, can_comm_seq(m.data));
        can_comm_unpack_motor_cmd(m.data, &last_motor_cmd);
        break;
>>>>>>> origin/main
      case CAN_ID_MOTOR_STATUS:
        can_seq_update(&motor_st, can_comm_seq(m.data));
        can_comm_unpack_motor_status(m.data, &last_motor_st);
        break;
<<<<<<< HEAD
#endif
      default:
        break;
>>>>>>> Stashed changes
=======
      default:
        break;
>>>>>>> origin/main
    }
  }
}

static const char *twai_state_str(twai_state_t st)
{
<<<<<<< HEAD
<<<<<<< Updated upstream
  Serial.printf("  %-6s ok=%lu persi=%lu doppi=%lu\n", name,
                (unsigned long)t->rx_ok, (unsigned long)t->rx_lost, (unsigned long)t->rx_dup);
=======
  switch (st)
  {
    case TWAI_STATE_RUNNING:    return "RUNNING";
    case TWAI_STATE_BUS_OFF:    return "BUS_OFF";
    case TWAI_STATE_RECOVERING: return "RECOVERING";
    case TWAI_STATE_STOPPED:
    default:                    return "STOPPED";
  }
}

#if CAN_PAIR_TEST_MODE

static void print_pair_stats(const twai_status_info_t *s)
{
  const bool tx_ok = (last_tx_queued != 0u) &&
                     (s->state == TWAI_STATE_RUNNING) &&
                     (s->tx_error_counter == 0u) &&
                     (s->tx_failed_count == prev_tx_failed);
  prev_tx_failed = s->tx_failed_count;

  Serial.printf("[ESP32] State=%s | TX 0x040: %s | RX da H7 (0x020/0x030): count=%lu, last_seq=%u | TEC=%lu REC=%lu\n",
                twai_state_str(s->state),
                tx_ok ? "OK" : "ERR",
                (unsigned long)h7_rx_count,
                (unsigned)h7_last_seq,
                (unsigned long)s->tx_error_counter,
                (unsigned long)s->rx_error_counter);
}

#else

=======
  switch (st)
  {
    case TWAI_STATE_RUNNING:    return "ATTIVO";
    case TWAI_STATE_BUS_OFF:    return "BUS_OFF";
    case TWAI_STATE_RECOVERING: return "RIPRISTINO";
    case TWAI_STATE_STOPPED:
    default:                    return "FERMO";
  }
}

>>>>>>> origin/main
static void format_remote_mode(uint8_t mode, char *buf, size_t buf_len)
{
  if ((mode & CAN_REM_MODE_ESTOP) != 0u)
  {
    snprintf(buf, buf_len, "ESTOP");
    return;
  }
  if ((mode & CAN_REM_MODE_AUTOPILOT) != 0u)
  {
    snprintf(buf, buf_len, "AUTOPILOT");
    return;
  }
  if ((mode & CAN_REM_MODE_PIVOT_180) != 0u)
  {
    snprintf(buf, buf_len, "PIVOT180");
    return;
  }
  if ((mode & CAN_REM_MODE_REV_ROT180) != 0u)
  {
    snprintf(buf, buf_len, "MANUALE+RETRO180");
    return;
  }
  snprintf(buf, buf_len, "MANUALE");
}

static void print_track(const char *label, const CanSeqTrack *t, const char *extra)
{
  Serial.printf("  %-35s: rx=%-6lu persi=%-4lu doppi=%-4lu%s\n",
                label,
                (unsigned long)t->rx_ok,
                (unsigned long)t->rx_lost,
                (unsigned long)t->rx_dup,
                (extra != nullptr) ? extra : "");
<<<<<<< HEAD
>>>>>>> Stashed changes
=======
>>>>>>> origin/main
}

static void print_stats(const twai_status_info_t *s)
{
<<<<<<< HEAD
<<<<<<< Updated upstream
  Serial.printf("CAN tec=%lu rec=%lu bus_off=%lu tx_ok=%lu tx_fail=%lu | ESP-NOW rx=%lu scartati=%lu\n",
                (unsigned long)s->tx_error_counter, (unsigned long)s->rx_error_counter, (unsigned long)bus_off,
                (unsigned long)can_tx_ok, (unsigned long)can_tx_fail,
                (unsigned long)espnow_rx, (unsigned long)rx.bad);
  print_track("0x020", &hb_h7);
  print_track("0x021", &hb_g4);
  print_track("0x030", &motor_cmd);
  print_track("0x050", &motor_st);
=======
=======
>>>>>>> origin/main
  char mode_str[24];
  char cmd_extra[64] = "";
  char st_extra[80]  = "";
  const bool link_ok = ((last_remote_tx.flag & CAN_REM_FLAG_LINK_OK) != 0u);

  format_remote_mode(last_remote_tx.mode, mode_str, sizeof(mode_str));

  if (motor_cmd.rx_ok > 0u)
  {
    snprintf(cmd_extra, sizeof(cmd_extra), " | v_sx=%d v_dx=%d EN=%u",
             (int)last_motor_cmd.v_sx,
             (int)last_motor_cmd.v_dx,
             ((last_motor_cmd.flag & CAN_CMD_FLAG_ENABLE) != 0u) ? 1u : 0u);
  }
  if (motor_st.rx_ok > 0u)
  {
    snprintf(st_extra, sizeof(st_extra), " | vel_sx=%d vel_dx=%d EN=%u STOP=%u TOUT=%u",
             (int)last_motor_st.vel_sx,
             (int)last_motor_st.vel_dx,
             ((last_motor_st.flag & CAN_MST_FLAG_ENABLE) != 0u) ? 1u : 0u,
             ((last_motor_st.flag & CAN_MST_FLAG_STOP) != 0u) ? 1u : 0u,
             ((last_motor_st.flag & CAN_MST_FLAG_TIMEOUT) != 0u) ? 1u : 0u);
  }

  Serial.println("================ STATO ESP32 ROVER ================");
  Serial.printf("[ESP-NOW Radiocomando] LINK=%s | rx=%lu scartati=%lu | vel=%+d%% sterzo=%+d%% | modo=%s\n",
                link_ok ? "OK" : "ASSENTE",
                (unsigned long)espnow_rx,
                (unsigned long)rx.bad,
                (int)last_remote_tx.j2_x,
                (int)last_remote_tx.j1_y,
                link_ok ? mode_str : "-");
<<<<<<< HEAD
  Serial.printf("[CAN Bus] stato=%s | TX 0x040 (ESP32->H7,G4): ok=%lu falliti=%lu | errori TEC=%lu REC=%lu crc_err=%lu bus_off=%lu\n",
=======
  Serial.printf("[CAN Bus] stato=%s | TX 0x040 (ESP32->H7,G4): ok=%lu falliti=%lu | errori TEC=%lu REC=%lu bus_off=%lu\n",
>>>>>>> origin/main
                twai_state_str(s->state),
                (unsigned long)can_tx_ok,
                (unsigned long)can_tx_fail,
                (unsigned long)s->tx_error_counter,
                (unsigned long)s->rx_error_counter,
<<<<<<< HEAD
                (unsigned long)can_crc_err,
=======
>>>>>>> origin/main
                (unsigned long)bus_off);
  Serial.println("[CAN RX dalle altre schede]:");
  print_track("0x010 STOP emergenza (H7/G4->G40)", &stop_frame, "");
  print_track("0x020 Heartbeat H7   (H7->tutti)",  &hb_h7,      "");
  print_track("0x021 Heartbeat G4   (G4->tutti)",  &hb_g4,      "");
  print_track("0x030 Comandi motori (H7->G40)",    &motor_cmd,  cmd_extra);
  print_track("0x050 Stato motori   (G40->H7,G4)", &motor_st,   st_extra);
<<<<<<< HEAD
>>>>>>> Stashed changes
=======
>>>>>>> origin/main
}

#endif

/*
 * Macchina a stati del nodo CAN.
 *
 *   ST_INIT --ok--> ST_RUN --bus-off--> ST_BUS_OFF --> ST_RECOVERING --fine--> ST_RUN
 *      |
 *      +--errore--> ST_ERROR --dopo 1 s--> ST_INIT
 */
typedef enum : uint8_t
{
  ST_INIT       = 0x00,
  ST_RUN        = 0x01,
  ST_BUS_OFF    = 0x02,
  ST_RECOVERING = 0x03,
  ST_ERROR      = 0x04
} NodeState;

static NodeState state = ST_INIT;
static uint32_t  error_since_ms;

void fsm_logic(void)
{
  uint32_t now = millis();
  twai_status_info_t s = {};

  switch (state)
  {
    case ST_INIT:
    {
      twai_general_config_t g_config = TWAI_GENERAL_CONFIG_DEFAULT(
          (gpio_num_t)CAN_TX_PIN,
          (gpio_num_t)CAN_RX_PIN,
          TWAI_MODE_NORMAL
      );

      g_config.rx_queue_len = 16;   /* margine se la seriale rallenta il loop */
      twai_timing_config_t t_config = TWAI_TIMING_CONFIG_500KBITS();
      twai_filter_config_t f_config = TWAI_FILTER_CONFIG_ACCEPT_ALL();

      if (twai_driver_install(&g_config, &t_config, &f_config) == ESP_OK && twai_start() == ESP_OK) {
#if CAN_PAIR_TEST_MODE
        Serial.println("[ESP32] CAN_PAIR_TEST_MODE attivo (TWAI 500k, GPIO4 TX / GPIO5 RX)");
        last_tx_queued = 0u;
        prev_tx_failed = 0u;
#else
        Serial.println("Driver CAN avviato correttamente");
#endif
        last_remote_ms = last_print_ms = now;
        state = ST_RUN;
      } else {
        Serial.println("[ESP32] Errore avvio driver CAN");
        twai_driver_uninstall();   /* se l'install era riuscita, si riparte da zero */
        error_since_ms = now;
        state = ST_ERROR;
      }
      break;
    }

    case ST_RUN:
      can_receive();

#if CAN_PAIR_TEST_MODE
      if ((now - last_remote_ms) >= PAIR_TX_PERIOD_MS)
      {
        last_remote_ms += PAIR_TX_PERIOD_MS;
        send_remote(now);

        if ((twai_get_status_info(&s) == ESP_OK) && (s.state == TWAI_STATE_BUS_OFF))
        {
          state = ST_BUS_OFF;
        }
      }

      if ((now - last_print_ms) >= STATS_PERIOD_MS)
      {
        last_print_ms += STATS_PERIOD_MS;
        (void)twai_get_status_info(&s);
        print_pair_stats(&s);
      }
#else
      if (rx_send_now != 0u)
      {
        send_remote(now);   /* comando del radiocomando (es. E-STOP): subito */
      }
      if ((now - last_remote_ms) >= REMOTE_PERIOD_MS)
      {
        last_remote_ms += REMOTE_PERIOD_MS;
        send_remote(now);

        if ((twai_get_status_info(&s) == ESP_OK) && (s.state == TWAI_STATE_BUS_OFF))
        {
          state = ST_BUS_OFF;
        }
      }

      if ((now - last_print_ms) >= STATS_PERIOD_MS)
      {
        last_print_ms += STATS_PERIOD_MS;
        (void)twai_get_status_info(&s);
        print_stats(&s);
      }
#endif
      break;

    case ST_BUS_OFF:
      bus_off++;
      twai_initiate_recovery();
      state = ST_RECOVERING;
      break;

    case ST_RECOVERING:
      if ((twai_get_status_info(&s) == ESP_OK) && (s.state == TWAI_STATE_STOPPED))
      {
        twai_start();
        last_remote_ms = now;
        state = ST_RUN;
      }
#if CAN_PAIR_TEST_MODE
      if ((now - last_print_ms) >= STATS_PERIOD_MS)
      {
        last_print_ms += STATS_PERIOD_MS;
        (void)twai_get_status_info(&s);
        print_pair_stats(&s);
      }
#endif
      break;

    case ST_ERROR:
    default:
      if ((now - error_since_ms) >= STATS_PERIOD_MS)
      {
        state = ST_INIT;
      }
      break;
  }
}

void fsm_logic_init(void)
{
#if !CAN_PAIR_TEST_MODE
  remote_rx_init(&rx);
  espnow_start();
#endif
  state = ST_INIT;
}
