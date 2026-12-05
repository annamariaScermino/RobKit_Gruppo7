/**
 * @file    fsm_logic.h
 * @brief   H7: macchina a stati della comunicazione CAN (MCP2515 su SPI5).
 *
 * Ogni 20 ms invia l'heartbeat 0x020 e il comando 0x030 (velocità 0, ENABLE 0),
 * riceve 0x021 dal G4 e 0x050 dal G0 (tramite ESP32) e misura il tempo di
 * andata e ritorno H7 -> G0 -> H7 grazie all'eco del seq nel byte B5 di 0x050.
 * I contatori si guardano col debugger (Live Watch) su g_h7_stats.
 * Con CAN_H7_LOOPBACK definito l'MCP2515 riceve i propri frame (prova da solo).
 */
#ifndef FSM_LOGIC_H
#define FSM_LOGIC_H

#include <stdint.h>
#include "can_comm.h"

typedef struct
{
  CanSeqTrack hb_g4;        /**< 0x021 */
  CanSeqTrack g0_status;    /**< 0x050 */
  CanSeqTrack hb_h7_loop;   /**< 0x020, solo in loopback */
  uint32_t tx_ok;
  uint32_t tx_busy;         /**< buffer di trasmissione ancora occupato */
  uint32_t rx_other;        /**< ID non previsti, estesi o remote */
  uint32_t rx_overflow;     /**< frame persi perché l'MCP2515 era pieno */
  uint32_t bus_off;
  uint32_t spi_err;
  uint32_t init_fail;
  uint8_t  tec;
  uint8_t  rec;
  uint32_t rtt_count;       /**< risposte 0x050 con l'eco giusta */
  uint32_t rtt_min_us;
  uint32_t rtt_max_us;
  uint32_t rtt_sum_us;      /**< media = rtt_sum_us / rtt_count */
  uint32_t rtt_mismatch;    /**< eco diversa dall'ultimo 0x030 inviato */
} H7CommStats;

extern volatile H7CommStats g_h7_stats;

void fsm_logic_init(void);

/** Da chiamare ogni 1 ms (task FreeRTOS): esegue un passo della macchina a stati. */
void fsm_logic(void);

#endif /* FSM_LOGIC_H */
