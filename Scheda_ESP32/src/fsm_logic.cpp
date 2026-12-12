/**
 * @file    fsm_logic.cpp
 * @brief   ESP32-S3 del rover: nodo CAN (TWAI) e ricevitore ESP-NOW del radiocomando.
 *
 * - ESP-NOW -> CAN: ogni 20 ms l'ultimo pacchetto del radiocomando diventa
 *   il frame 0x040 (joystick e pulsanti) per H7 e G4. Se non arrivano
 *   pacchetti da REMOTE_TIMEOUT_MS il bit LINK_OK va a 0 e assi e pulsanti a 0.
 * - CAN: conta i frame 0x020, 0x021, 0x030, 0x050 per la diagnostica.
 * - Ogni secondo i contatori sulla console USB (porta "USB" della DevKit).
 */
#include <Arduino.h>
#include <WiFi.h>
#include <esp_now.h>
#include "driver/twai.h"
#include "can_comm.h"
#include "controller/controller_config.h"   /* ControllerPacket del radiocomando */
#include "fsm_logic.h"

#define CAN_TX_PIN 4
#define CAN_RX_PIN 5

#define REMOTE_PERIOD_MS     20u    /* periodo del frame 0x040 */
#define REMOTE_TIMEOUT_MS    100u   /* oltre questo il radiocomando è perso */
#define STATS_PERIOD_MS      1000u

/* Contatori del test di comunicazione */
static CanSeqTrack hb_h7, hb_g4, motor_cmd, motor_st;
static uint32_t can_tx_ok, can_tx_fail, bus_off;

static uint8_t  remote_seq;
static uint32_t last_remote_ms, last_print_ms;

/* Ultimo pacchetto ESP-NOW: lo scrive la callback del Wi-Fi, lo legge il loop. */
static portMUX_TYPE       rx_mux = portMUX_INITIALIZER_UNLOCKED;
static ControllerPacket   rx_pkt;
static uint32_t           rx_ms;        /* millis() dell'ultimo pacchetto valido */
static uint8_t            rx_valid;     /* 0 finché non arriva il primo */
static uint8_t            rx_events;    /* pressioni accumulate tra due 0x040 */
static volatile uint32_t  espnow_rx, espnow_bad;
static uint8_t            espnow_ready;

static void on_espnow_rx(const uint8_t *data, int len)
{
  ControllerPacket p;

  if ((len != (int)sizeof(ControllerPacket)) || (data[0] != PACKET_MAGIC))
  {
    espnow_bad++;
    return;
  }
  memcpy(&p, data, sizeof p);
  portENTER_CRITICAL(&rx_mux);
  rx_pkt = p;
  rx_ms = millis();
  rx_valid = 1u;
  rx_events |= p.btn_events;   /* nessuna pressione si perde tra due frame CAN */
  portEXIT_CRITICAL(&rx_mux);
  espnow_rx++;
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

/* Asse del joystick da -1000..+1000 a -100..+100 */
static int8_t axis_pct(int16_t v)
{
  if (v > 1000)  { v = 1000; }
  if (v < -1000) { v = -1000; }
  return (int8_t)(v / 10);
}

static void send_remote(uint32_t now)
{
  ControllerPacket p;
  CanRemoteCmd r = {};
  uint8_t valid, events;
  uint32_t age;
  twai_message_t m = {};

  portENTER_CRITICAL(&rx_mux);
  p = rx_pkt;
  valid = rx_valid;
  age = ((int32_t)(now - rx_ms) > 0) ? (now - rx_ms) : 0u;   /* pacchetto arrivato dopo now */
  events = rx_events;
  rx_events = 0u;
  portEXIT_CRITICAL(&rx_mux);

  if ((valid != 0u) && (age < REMOTE_TIMEOUT_MS))
  {
    r.j1_x = axis_pct(p.j1_x);
    r.j1_y = axis_pct(p.j1_y);
    r.j2_x = axis_pct(p.j2_x);
    r.j2_y = axis_pct(p.j2_y);
    r.flag = (uint8_t)(CAN_REM_FLAG_LINK_OK |
                       (((p.sw_state & 0x01u) != 0u) ? CAN_REM_FLAG_J1_SW : 0u) |
                       (((p.sw_state & 0x02u) != 0u) ? CAN_REM_FLAG_J2_SW : 0u) |
                       ((p.btn_state & 0x07u) << CAN_REM_FLAG_BTN_SHIFT));
    r.btn_events = (uint8_t)(events & 0x07u);
  }
  /* senza link: assi, pulsanti e LINK_OK restano a 0 */
  r.age_10ms = (valid == 0u) ? 255u : (uint8_t)((age / 10u > 255u) ? 255u : age / 10u);

  m.identifier = CAN_ID_REMOTE_CMD;
  m.data_length_code = CAN_COMM_DLC;
  can_comm_pack_remote(m.data, &r, remote_seq++);   /* seq avanza anche se l'invio fallisce */
  if (twai_transmit(&m, 0) == ESP_OK)
  {
    can_tx_ok++;
  }
  else
  {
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
                (unsigned long)espnow_rx, (unsigned long)espnow_bad);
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
  espnow_start();
  state = ST_INIT;
}
