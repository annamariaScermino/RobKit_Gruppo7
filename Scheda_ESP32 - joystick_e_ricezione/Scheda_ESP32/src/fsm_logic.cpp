/**
 * @file    fsm_logic.cpp
 * @brief   ESP32-S3: macchina a stati del ponte tra bus CAN (TWAI) e UART verso G0.
 *
 * - CAN -> UART: 0x010 e 0x030 vengono mandati al G0 senza toccare il payload.
 * - UART -> CAN: le trame 0x50 del G0 diventano frame CAN 0x050.
 * - Ogni 20 ms una trama keep-alive verso il G0.
 * - Ogni secondo i contatori sulla console USB (porta "USB" della DevKit).
 */
#include <Arduino.h>
#include "driver/twai.h"
#include "can_comm.h"
#include "uart_frame.h"
#include "fsm_logic.h"

#define CAN_TX_PIN 4
#define CAN_RX_PIN 5
#define UART_RX_PIN 44   /* "RX" della DevKit nello schema */
#define UART_TX_PIN 43   /* "TX" della DevKit nello schema */
#define UART_BAUD   230400

#define CAN_ID_STOP          0x010u
#define KEEPALIVE_PERIOD_MS  20u
#define PRINT_PERIOD_MS      1000u

/* Contatori del test di comunicazione */
static CanSeqTrack hb_h7, hb_g4, motor_cmd, g0_status;
static uint32_t can_to_uart, uart_to_can, can_tx_fail, uart_discarded, bus_off;

static uint8_t     uart_seq;
static UartParser  parser;
static uint32_t    last_keepalive_ms, last_print_ms;

static void uart_send(uint8_t id, const uint8_t *data, uint8_t len)
{
  UartFrame f;
  uint8_t buf[UART_FRAME_MAX];

  f.id = id;
  f.seq = uart_seq++;
  f.len = len;
  if (len > 0u)
  {
    memcpy(f.payload, data, len);
  }
  Serial2.write(buf, uart_frame_encode(buf, &f));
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
      case CAN_ID_HB_H7: can_seq_update(&hb_h7, can_comm_seq(m.data)); break;
      case CAN_ID_HB_G4: can_seq_update(&hb_g4, can_comm_seq(m.data)); break;
      case CAN_ID_MOTOR_CMD:
        can_seq_update(&motor_cmd, can_comm_seq(m.data));
        uart_send((uint8_t)m.identifier, m.data, CAN_COMM_DLC);
        can_to_uart++;
        break;
      case CAN_ID_STOP:
        uart_send((uint8_t)m.identifier, m.data, CAN_COMM_DLC);
        can_to_uart++;
        break;
      default: break;
    }
  }
}

static void uart_receive(void)
{
  while (Serial2.available() > 0)
  {
    int r = uart_parser_feed(&parser, (uint8_t)Serial2.read());
    if (r < 0)
    {
      uart_discarded++;
    }
    else if ((r > 0) && (parser.frame.id == (uint8_t)CAN_ID_G0_STATUS) &&
             (parser.frame.len == CAN_COMM_DLC))
    {
      twai_message_t m = {};
      m.identifier = CAN_ID_G0_STATUS;
      m.data_length_code = CAN_COMM_DLC;
      memcpy(m.data, parser.frame.payload, CAN_COMM_DLC);
      can_seq_update(&g0_status, can_comm_seq(m.data));
      if (twai_transmit(&m, 0) == ESP_OK)
      {
        uart_to_can++;
      }
      else
      {
        can_tx_fail++;
      }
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
  Serial.printf("CAN tec=%lu rec=%lu bus_off=%lu | ponte can->uart=%lu uart->can=%lu tx_fail=%lu uart_scartati=%lu\n",
                (unsigned long)s->tx_error_counter, (unsigned long)s->rx_error_counter, (unsigned long)bus_off,
                (unsigned long)can_to_uart, (unsigned long)uart_to_can, (unsigned long)can_tx_fail,
                (unsigned long)uart_discarded);
  print_track("0x020", &hb_h7);
  print_track("0x021", &hb_g4);
  print_track("0x030", &motor_cmd);
  print_track("0x050", &g0_status);
}

/*
 * Macchina a stati del ponte.
 *
 *   ST_INIT --ok--> ST_RUN --bus-off--> ST_BUS_OFF --> ST_RECOVERING --fine--> ST_RUN
 *      |                                                    
 *      +--errore--> ST_ERROR --dopo 1 s--> ST_INIT
 *
 * Bus-off: con troppi errori sul bus il TWAI smette di trasmettere.
 * Il ripristino si chiede con twai_initiate_recovery(); quando il driver
 * torna in STOPPED il ripristino è finito e si riparte con twai_start().
 */
typedef enum : uint8_t
{
  ST_INIT       = 0x00,
  ST_RUN        = 0x01,
  ST_BUS_OFF    = 0x02,
  ST_RECOVERING = 0x03,
  ST_ERROR      = 0x04
} BridgeState;

static BridgeState state = ST_INIT;
static uint32_t    error_since_ms;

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

      twai_timing_config_t t_config = TWAI_TIMING_CONFIG_500KBITS();

      twai_filter_config_t f_config = TWAI_FILTER_CONFIG_ACCEPT_ALL();

      // Installa e avvia il CAN
      // Si deve provare collegando la scheda al PC
      if (twai_driver_install(&g_config, &t_config, &f_config) == ESP_OK && twai_start() == ESP_OK) {
        Serial.println("Driver CAN avviato correttamente");
        last_keepalive_ms = last_print_ms = now;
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
      uart_receive();

      if ((now - last_keepalive_ms) >= KEEPALIVE_PERIOD_MS)
      {
        last_keepalive_ms += KEEPALIVE_PERIOD_MS;
        uart_send(UART_ID_KEEPALIVE, NULL, 0u);

        if ((twai_get_status_info(&s) == ESP_OK) && (s.state == TWAI_STATE_BUS_OFF))
        {
          state = ST_BUS_OFF;
        }
      }

      if ((now - last_print_ms) >= PRINT_PERIOD_MS)
      {
        last_print_ms += PRINT_PERIOD_MS;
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
      /* la UART continua a funzionare: keep-alive e risposte del G0 */
      uart_receive();
      if ((now - last_keepalive_ms) >= KEEPALIVE_PERIOD_MS)
      {
        last_keepalive_ms += KEEPALIVE_PERIOD_MS;
        uart_send(UART_ID_KEEPALIVE, NULL, 0u);
      }
      if ((twai_get_status_info(&s) == ESP_OK) && (s.state == TWAI_STATE_STOPPED))
      {
        twai_start();
        state = ST_RUN;
      }
      break;

    case ST_ERROR:
    default:
      if ((now - error_since_ms) >= PRINT_PERIOD_MS)
      {
        state = ST_INIT;
      }
      break;
  }
}

void fsm_logic_init(void)
{
  Serial2.begin(UART_BAUD, SERIAL_8E1, UART_RX_PIN, UART_TX_PIN);
  uart_parser_reset(&parser);
  state = ST_INIT;
}
