/**
 * @file    fsm_logic.h
 * @brief   H7: macchina a stati della comunicazione CAN (MCP2515 su SPI5).
 *
 * Ogni 20 ms invia l'heartbeat 0x020 e il comando 0x030 (velocità 0, ENABLE 0),
 * riceve 0x021 dal G4, 0x040 dal radiocomando (tramite ESP32) e 0x050 dalla
 * G40 motori, e misura il tempo di andata e ritorno H7 -> G40 -> H7 grazie
 * all'eco del seq nel byte B5 di 0x050.
 * I contatori si guardano col debugger (Live Watch) su g_h7_stats.
 * Con CAN_H7_LOOPBACK definito l'MCP2515 riceve i propri frame (prova da solo).
 */
#ifndef FSM_LOGIC_H
#define FSM_LOGIC_H

#include <stdint.h>
#include "can_comm.h"

/* 1 = test a coppie Ping-Pong (500 ms) con stampa su USART3 (115200); 0 = firmware rover FreeRTOS */
#ifndef CAN_PAIR_TEST_MODE
#define CAN_PAIR_TEST_MODE  1
#endif

typedef struct
{
  CanSeqTrack hb_g4;        /**< 0x021 */
  CanSeqTrack remote;       /**< 0x040 */
  CanSeqTrack motor_st;     /**< 0x050 */
  CanSeqTrack hb_h7_loop;   /**< 0x020, solo in loopback */
  uint32_t tx_ok;
  uint32_t tx_busy;         /**< buffer di trasmissione ancora occupato */
  uint32_t rx_other;        /**< ID non previsti, estesi o remote */
  uint32_t crc_err;         /**< 0x050 con CRC sbagliato (scartati) */
  uint32_t rx_overflow;     /**< frame persi perché l'MCP2515 era pieno */
  uint32_t bus_off;
  uint32_t spi_err;
  uint32_t init_fail;
  uint8_t  tec;
  uint8_t  rec;
  uint8_t  eflg;            /**< registro EFLG MCP2515 */
  uint32_t rtt_count;       /**< risposte 0x050 con l'eco giusta */
  uint32_t rtt_min_us;
  uint32_t rtt_max_us;
  uint32_t rtt_sum_us;      /**< media = rtt_sum_us / rtt_count */
  uint32_t rtt_mismatch;    /**< eco diversa dall'ultimo 0x030 inviato */
  CanRemoteCmd   remote_last;  /**< ultimo 0x040 (joystick e pulsanti) */
  CanMotorStatus motor_last;   /**< ultimo 0x050 (velocità misurate e flag) */
} H7CommStats;

extern volatile H7CommStats g_h7_stats;

/** Vista piatta per STM32CubeIDE Live Expressions (senza seriale). */
typedef struct
{
  uint32_t alive_ticks;      /**< incrementa a ogni passo (~1000/s): conferma loop attivo */
  uint8_t  fsm_state;        /**< 0=INIT, 1=RUN, 2=ERROR */
  uint8_t  tec;              /**< TX Error Counter MCP2515 (0=ok, 128=nessun ACK) */
  uint8_t  rec;              /**< RX Error Counter MCP2515 */
  uint8_t  eflg;             /**< registro EFLG MCP2515 */
  uint8_t  tx_bus_ok;        /**< 1 se ultimo TX confermato sul bus (TEC=0, no TXERR/TXBO) */
  uint32_t init_fail;        /**< errori mcp2515_init (SPI/MCP2515) */
  uint32_t spi_err;          /**< errori SPI5 */
  uint32_t bus_off;          /**< eventi bus-off */
  uint32_t tx_ok;            /**< frame TX inviati (0x020 + 0x030, ~100/s) */
  uint32_t tx_busy;          /**< buffer TX occupato */
  uint32_t rx_g4_ok;         /**< 0x021 da G4 */
  uint32_t rx_g4_lost;       /**< 0x021 persi */
  uint32_t rx_esp_ok;        /**< 0x040 da ESP32 */
  uint32_t rx_esp_lost;      /**< 0x040 persi */
  uint32_t rx_g40_ok;        /**< 0x050 da G40 */
  uint32_t rx_g40_lost;      /**< 0x050 persi */
  uint32_t crc_err;          /**< 0x050 con CRC errato */
  uint32_t rx_overflow;      /**< overflow RX MCP2515 */
  uint32_t rtt_count;        /**< round-trip H7->G40->H7 misurati */
  uint32_t rtt_max_us;       /**< RTT massimo [us] */
  uint8_t  g40_flag;         /**< flag stato G40 (bit0=EN, bit1=STOP, bit2=TIMEOUT) */
  uint8_t  esp_link_ok;      /**< 1 se link ESP-NOW attivo */
} H7CanLiveWatch;

extern volatile H7CanLiveWatch g_h7_can_live;

void fsm_logic_init(void);

/** Da chiamare ogni 1 ms (task FreeRTOS): esegue un passo della macchina a stati. */
void fsm_logic(void);

#endif /* FSM_LOGIC_H */
