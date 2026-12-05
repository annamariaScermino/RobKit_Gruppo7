/**
 * @file    fsm_logic.h
 * @brief   G0: macchina a stati della comunicazione UART con l'ESP32.
 *
 * Riceve le trame dell'ESP32 su USART1 (PB6 TX, PB7 RX, 230400 8E1) e a ogni
 * comando 0x30 risponde con una trama 0x50 che riporta il seq del comando.
 * I contatori si guardano col debugger (Live Watch) su g_g0_stats.
 * Non tocca i pin dei motori.
 */
#ifndef FSM_LOGIC_H
#define FSM_LOGIC_H

#include <stdint.h>
#include "can_comm.h"

typedef struct
{
  CanSeqTrack cmd;          /**< comandi 0x30: ricevuti, persi, doppi */
  uint32_t keepalive;       /**< trame keep-alive dell'ESP32 */
  uint32_t stop;            /**< trame 0x10 */
  uint32_t other;           /**< trame con ID non previsto */
  uint32_t discarded;       /**< byte scartati o trame troncate */
  uint32_t tx_replies;      /**< risposte 0x50 inviate */
  uint32_t tx_fail;
  uint32_t reply_overrun;   /**< nuovo comando prima di aver risposto al precedente */
  uint32_t err_parity;      /**< errori di parità (8E1) */
  uint32_t err_frame;
  uint32_t err_noise;
  uint32_t err_overrun;
  uint32_t rx_restarts;     /**< ricezione riavviata dopo un errore */
} G0CommStats;

extern volatile G0CommStats g_g0_stats;

/** Da chiamare una volta dopo le MX_..._Init(). */
void fsm_logic_init(void);

/** Da chiamare nel while(1): esegue un passo della macchina a stati. */
void fsm_logic(void);

#endif /* FSM_LOGIC_H */
