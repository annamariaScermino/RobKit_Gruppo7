/**
 * @file    main_controller.cpp
 * @brief   Entry point del controller ESP32-S3: campiona 2 joystick + 3 pulsanti
 *          e trasmette periodicamente via ESP-NOW Unicast.
 */
#include <Arduino.h>

#include "controller_config.h"
#include "input_manager.h"
#include "espnow_comm.h"

static uint16_t pkt_seq         = 0u;
static uint32_t last_tx_ms      = 0u;
static uint32_t last_print_ms   = 0u;
static bool     espnow_ready    = false;

static InputState last_input = {};

void setup()
{
  Serial.begin(115200);
  delay(200);

  Serial.println("\n=== Controller ESP-NOW (ESP32-S3) ===");
  input_manager_init();
  espnow_ready = espnow_comm_init(CONTROLLER_PEER_MAC);

  last_tx_ms    = millis();
  last_print_ms = millis();
}

void loop()
{
  const uint32_t now = millis();

  if ((now - last_tx_ms) >= TX_PERIOD_MS)
  {
    last_tx_ms = now;

    /* Azzera gli eventi interrupt solo se ESP-NOW e' pronto per inviarli */
    input_manager_read(&last_input, espnow_ready);

    if (espnow_ready)
    {
      ControllerPacket pkt;
      pkt.magic      = PACKET_MAGIC;
      pkt.seq        = pkt_seq++;
      pkt.j1_x       = last_input.j1_x;
      pkt.j1_y       = last_input.j1_y;
      pkt.j2_x       = last_input.j2_x;
      pkt.j2_y       = last_input.j2_y;
      pkt.sw_state   = last_input.sw_state;
      pkt.btn_state  = last_input.btn_state;
      pkt.btn_events = last_input.btn_events;

      espnow_comm_send(&pkt);
    }
  }

  if ((now - last_print_ms) >= PRINT_PERIOD_MS)
  {
    last_print_ms = now;
    EspNowStats st = espnow_comm_get_stats();

    Serial.printf("J1=(%5d,%5d) J2=(%5d,%5d) SW=0x%02X BTN=0x%02X | TX ok=%lu fail=%lu q_err=%lu ack=%d\n",
                  last_input.j1_x, last_input.j1_y,
                  last_input.j2_x, last_input.j2_y,
                  last_input.sw_state, last_input.btn_state,
                  (unsigned long)st.tx_ok, (unsigned long)st.tx_fail,
                  (unsigned long)st.queue_err, st.last_ack_ok ? 1 : 0);
  }
}
