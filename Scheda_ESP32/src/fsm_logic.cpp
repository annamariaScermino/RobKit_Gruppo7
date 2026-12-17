/**
 * @file    fsm_logic.cpp
 * @brief   ESP32-S3 del rover: nodo CAN (TWAI) e ricevitore ESP-NOW del radiocomando.
 *
 * - ESP-NOW -> CAN: ogni 20 ms l'ultimo pacchetto del radiocomando diventa
 *   il frame 0x040 (joystick, pulsanti e modo: E-STOP, AUTOPILOT, retro 180°)
 *   per H7 e G4. Un comando a evento del radiocomando (P1, P2, P3, riarmo)
 *   fa partire subito uno 0x040 in più. Se non arrivano pacchetti da
 *   REMOTE_RX_TIMEOUT_MS il bit LINK_OK va a 0 e assi, pulsanti e modo a 0.
 *   La conversione è in remote_rx.c (provata sul PC).
 * - CAN: conta i frame 0x020, 0x021, 0x030, 0x050 per la diagnostica.
 * - Ogni secondo i contatori sulla console USB (porta "USB" della DevKit).
 */
#include <Arduino.h>
#include <WiFi.h>
#include <esp_now.h>
#include "driver/twai.h"
#include "can_comm.h"
#include "remote_rx.h"
#include "fsm_logic.h"

#define CAN_TX_PIN 4
#define CAN_RX_PIN 5

#define REMOTE_PERIOD_MS     20u    /* periodo del frame 0x040 */
#define STATS_PERIOD_MS      1000u

/* Contatori del test di comunicazione */
static CanSeqTrack hb_h7, hb_g4, motor_cmd, motor_st;
static uint32_t can_tx_ok, can_tx_fail, bus_off;

static uint8_t  remote_seq;
static uint32_t last_remote_ms, last_print_ms;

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

static void send_remote(uint32_t now)
{
  CanRemoteCmd r;
  twai_message_t m = {};

  portENTER_CRITICAL(&rx_mux);
  remote_rx_to_can(&rx, now, &r);
  rx_send_now = 0u;
  portEXIT_CRITICAL(&rx_mux);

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
      case CAN_ID_HB_H7:        can_seq_update(&hb_h7, can_comm_seq(m.data)); break;
      case CAN_ID_HB_G4:        can_seq_update(&hb_g4, can_comm_seq(m.data)); break;
      case CAN_ID_MOTOR_CMD:    can_seq_update(&motor_cmd, can_comm_seq(m.data)); break;
      case CAN_ID_MOTOR_STATUS: can_seq_update(&motor_st, can_comm_seq(m.data)); break;
      default: break;
    }
  }
}

static void print_track(const char *name, const CanSeqTrack *t)
{
  Serial.printf("  %-6s ok=%lu persi=%lu doppi=%lu\n", name,
                (unsigned long)t->rx_ok, (unsigned long)t->rx_lost, (unsigned long)t->rx_dup);
}

static void print_stats(const twai_status_info_t *s)
{
  Serial.printf("CAN tec=%lu rec=%lu bus_off=%lu tx_ok=%lu tx_fail=%lu | ESP-NOW rx=%lu scartati=%lu\n",
                (unsigned long)s->tx_error_counter, (unsigned long)s->rx_error_counter, (unsigned long)bus_off,
                (unsigned long)can_tx_ok, (unsigned long)can_tx_fail,
                (unsigned long)espnow_rx, (unsigned long)rx.bad);
  print_track("0x020", &hb_h7);
  print_track("0x021", &hb_g4);
  print_track("0x030", &motor_cmd);
  print_track("0x050", &motor_st);
}

/*
 * Macchina a stati del nodo CAN.
 *
 *   ST_INIT --ok--> ST_RUN --bus-off--> ST_BUS_OFF --> ST_RECOVERING --fine--> ST_RUN
 *      |
 *      +--errore--> ST_ERROR --dopo 1 s--> ST_INIT
 *
 * Bus-off: con troppi errori sul bus il TWAI smette di trasmettere.
 * Il ripristino si chiede con twai_initiate_recovery(); quando il driver
 * torna in STOPPED il ripristino è finito e si riparte con twai_start().
 * L'ESP-NOW continua a ricevere in tutti gli stati.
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

      // Installa e avvia il CAN
      // Si deve provare collegando la scheda al PC
      if (twai_driver_install(&g_config, &t_config, &f_config) == ESP_OK && twai_start() == ESP_OK) {
        Serial.println("Driver CAN avviato correttamente");
        last_remote_ms = last_print_ms = now;
        state = ST_RUN;
      } else {
        Serial.println("Errore avvio driver CAN");
        twai_driver_uninstall();   /* se l'install era riuscita, si riparte da zero */
        error_since_ms = now;
        state = ST_ERROR;
      }
      break;
    }

    case ST_RUN:
      can_receive();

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
  remote_rx_init(&rx);
  espnow_start();
  state = ST_INIT;
}
