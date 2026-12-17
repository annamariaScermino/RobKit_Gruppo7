/**
 * @file    espnow_comm.cpp
 * @brief   Implementazione ESP-NOW Unicast su ESP32-S3 (Arduino-ESP32 2.x / 3.x).
 */
#include "espnow_comm.h"

#include <Arduino.h>
#include <WiFi.h>
#include <esp_now.h>
#include <esp_idf_version.h>
#include <string.h>

static uint8_t target_mac[6] = { 0 };
static volatile uint32_t stat_tx_ok     = 0u;
static volatile uint32_t stat_tx_fail   = 0u;
static volatile uint32_t stat_queue_err = 0u;
static volatile bool     stat_last_ack  = false;

#if defined(ESP_ARDUINO_VERSION_MAJOR) && (ESP_ARDUINO_VERSION_MAJOR >= 3)
static void on_data_sent(const wifi_tx_info_t *info, esp_now_send_status_t status)
{
  (void)info;
#else
static void on_data_sent(const uint8_t *mac_addr, esp_now_send_status_t status)
{
  (void)mac_addr;
#endif
  if (status == ESP_NOW_SEND_SUCCESS)
  {
    stat_tx_ok = stat_tx_ok + 1u;
    stat_last_ack = true;
  }
  else
  {
    stat_tx_fail = stat_tx_fail + 1u;
    stat_last_ack = false;
  }
}

bool espnow_comm_init(const uint8_t *peer_mac)
{
  if (peer_mac == nullptr)
  {
    return false;
  }

  memcpy(target_mac, peer_mac, sizeof(target_mac));

  WiFi.mode(WIFI_STA);
  WiFi.disconnect();

  Serial.print("[ESP-NOW] MAC locale: ");
  Serial.println(WiFi.macAddress());

  if (esp_now_init() != ESP_OK)
  {
    Serial.println("[ESP-NOW] Errore esp_now_init()");
    return false;
  }

  if (esp_now_register_send_cb(on_data_sent) != ESP_OK)
  {
    Serial.println("[ESP-NOW] Errore esp_now_register_send_cb()");
    return false;
  }

  esp_now_peer_info_t peer_info = {};
  memcpy(peer_info.peer_addr, target_mac, sizeof(target_mac));
  peer_info.channel = ESPNOW_CHANNEL;
  peer_info.encrypt = false;

  if (esp_now_add_peer(&peer_info) != ESP_OK)
  {
    Serial.println("[ESP-NOW] Errore esp_now_add_peer()");
    return false;
  }

  Serial.printf("[ESP-NOW] Peer registrato: %02X:%02X:%02X:%02X:%02X:%02X\n",
                target_mac[0], target_mac[1], target_mac[2],
                target_mac[3], target_mac[4], target_mac[5]);
  return true;
}

bool espnow_comm_send(const ControllerPacket *pkt)
{
  if (pkt == nullptr)
  {
    return false;
  }

  esp_err_t res = esp_now_send(target_mac, (const uint8_t *)pkt, sizeof(ControllerPacket));
  if (res != ESP_OK)
  {
    stat_queue_err = stat_queue_err + 1u;
    return false;
  }
  return true;
}

bool espnow_comm_send_cmd(const SupervisorCmdPacket *cmd)
{
  if (cmd == nullptr)
  {
    return false;
  }

  esp_err_t res = esp_now_send(target_mac, (const uint8_t *)cmd, sizeof(SupervisorCmdPacket));
  if (res != ESP_OK)
  {
    stat_queue_err = stat_queue_err + 1u;
    return false;
  }
  return true;
}

EspNowStats espnow_comm_get_stats(void)
{
  EspNowStats s;
  s.tx_ok       = stat_tx_ok;
  s.tx_fail     = stat_tx_fail;
  s.queue_err   = stat_queue_err;
  s.last_ack_ok = stat_last_ack;
  return s;
}
