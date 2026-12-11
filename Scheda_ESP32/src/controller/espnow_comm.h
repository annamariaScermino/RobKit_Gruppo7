/**
 * @file    espnow_comm.h
 * @brief   Gestione connessione ESP-NOW Unicast, registrazione peer e statistiche TX.
 */
#ifndef ESPNOW_COMM_H
#define ESPNOW_COMM_H

#include <stdbool.h>
#include <stdint.h>
#include "controller_config.h"

/** Statistiche di trasmissione ESP-NOW. */
typedef struct
{
  uint32_t tx_ok;
  uint32_t tx_fail;
  uint32_t queue_err;
  bool     last_ack_ok;
} EspNowStats;

/**
 * Inizializza Wi-Fi in modalita' STA, avvia ESP-NOW, registra la callback
 * di trasmissione e aggiunge il peer unicast specificato.
 */
bool espnow_comm_init(const uint8_t *peer_mac);

/**
 * Invia un ControllerPacket al peer registrato.
 * Ritorna true se il pacchetto e' stato accodato correttamente.
 */
bool espnow_comm_send(const ControllerPacket *pkt);

/**
 * Restituisce una copia delle statistiche correnti di trasmissione.
 */
EspNowStats espnow_comm_get_stats(void);

#endif /* ESPNOW_COMM_H */
