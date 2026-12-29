/**
 * @file    can_g4.h
 * @brief   CAN del G4 (FDCAN1): manda 0x021 ogni 20 ms e riceve
 *          0x010, 0x020, 0x030, 0x040, 0x050 contando frame ricevuti e persi.
 *
 * I contatori si guardano col debugger (Live Watch) su g_can_stats.
 * Se si definisce CAN_G4_LOOPBACK il G4 parla da solo con se stesso:
 * serve per provarlo senza le altre schede.
 */
#ifndef CAN_G4_H
#define CAN_G4_H

#include <stdint.h>
#include "can_comm.h"

#define CAN_G4_HB_PERIOD_MS  20u

/* 1 = test a coppie Ping-Pong (risposta su 0x020 + toggle LED PA5); 0 = firmware rover */
#ifndef CAN_PAIR_TEST_MODE
#define CAN_PAIR_TEST_MODE   1
#endif

typedef struct
{
  CanSeqTrack hb_h7;       /**< 0x020 */
  CanSeqTrack stop;        /**< 0x010 */
  CanSeqTrack motor_cmd;   /**< 0x030 */
  CanSeqTrack remote;      /**< 0x040 */
  CanSeqTrack motor_st;    /**< 0x050 */
  CanSeqTrack hb_g4_loop;  /**< 0x021, solo in loopback */
  uint32_t tx_ok;
  uint32_t tx_fail;        /**< coda di invio piena */
  uint32_t rx_other;       /**< ID non previsti */
  uint32_t crc_err;        /**< 0x010 / 0x050 con CRC sbagliato (scartati) */
  uint32_t bus_off;        /**< volte in cui il CAN si è bloccato ed è ripartito */
  uint8_t  tec;            /**< errori in trasmissione (0 = tutto ok) */
  uint8_t  rec;            /**< errori in ricezione (0 = tutto ok) */
  uint8_t  remote_flag;    /**< B4 dell'ultimo 0x040 (bit0 = radiocomando collegato) */
  uint8_t  motor_flag;     /**< B4 dell'ultimo 0x050 (stop, timeout comandi) */
} CanG4Stats;

extern volatile CanG4Stats g_can_stats;

/** Da chiamare dopo MX_FDCAN1_Init(). */
void CanG4_Init(void);

/** Da chiamare nel while(1) con HAL_GetTick(). */
void CanG4_Poll(uint32_t now_ms);

#endif /* CAN_G4_H */
