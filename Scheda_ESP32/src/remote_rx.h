/**
 * @file    remote_rx.h
 * @brief   ESP32 del rover: dai pacchetti ESP-NOW del radiocomando al
 *          contenuto del frame CAN 0x040. Non usa Arduino, così si prova
 *          anche sul PC (Scheda_G4/Tests/test_esp32_remote_rx.c).
 *
 * Il radiocomando (src/controller) manda due pacchetti:
 * - ControllerPacket ogni 20 ms: assi ±JOY_SCALE_MAX, switch, pulsanti,
 *   mode_flags (retro 180°, E-STOP, rotazione in corso, AUTOPILOT);
 * - SupervisorCmdPacket a evento quando si preme un pulsante (P3 E-STOP
 *   ripetuto 3 volte, P1 guida, P2 retromarcia, P1+P2 riarmo, rotazione).
 * Qui entrambi aggiornano lo stato; il loop lo mette nello 0x040.
 * Lo stop 0x010 non parte da qui: lo mandano i supervisori (H7, G4)
 * quando vedono CAN_REM_MODE_ESTOP.
 */
#ifndef REMOTE_RX_H
#define REMOTE_RX_H

#include <stdint.h>
#include "can_comm.h"
#include "controller/controller_config.h"

#ifdef __cplusplus
extern "C" {
#endif

#define REMOTE_RX_TIMEOUT_MS  100u  /**< senza periodici da tanto: LINK_OK a 0 */

typedef struct
{
  ControllerPacket pkt;   /**< ultimo pacchetto periodico valido */
  uint32_t rx_ms;         /**< quando è arrivato */
  uint8_t  valid;         /**< 0 finché non arriva il primo periodico */
  uint8_t  events;        /**< pressioni accumulate tra due 0x040 */
  uint8_t  mode;          /**< CAN_REM_MODE_*, da periodici e comandi */
  uint32_t bad;           /**< pacchetti scartati (lunghezza, magic, comando) */
  uint32_t cmds;          /**< comandi a evento accettati */
} RemoteRx;

void remote_rx_init(RemoteRx *s);

/**
 * @brief Elabora un pacchetto ESP-NOW.
 * @return -1 scartato, 0 periodico, 1 comando: lo 0x040 va mandato subito.
 */
int remote_rx_feed(RemoteRx *s, const uint8_t *data, int len, uint32_t now);

/**
 * @brief Contenuto dello 0x040 all'istante now; azzera le pressioni.
 *        Senza link (mai arrivato o più vecchio di REMOTE_RX_TIMEOUT_MS)
 *        assi, pulsanti, modo e LINK_OK restano a 0. In E-STOP assi a 0.
 */
void remote_rx_to_can(RemoteRx *s, uint32_t now, CanRemoteCmd *out);

/** Invio dello 0x040 fallito: rimette le pressioni per il frame dopo. */
void remote_rx_tx_failed(RemoteRx *s, const CanRemoteCmd *sent);

#ifdef __cplusplus
}
#endif

#endif /* REMOTE_RX_H */
