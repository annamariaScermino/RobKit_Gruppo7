/**
 * @file    can_g40.h
 * @brief   CAN della G40 motori (FDCAN2, PB13 TX / PB12 RX).
 *
 * Riceve 0x010 (stop) e 0x030 (riferimenti di velocità sx/dx) e manda
 * 0x050 (velocità misurate, flag, eco del seq dell'ultimo 0x030).
 *
 * Riferimenti a 0 se:
 * - arriva 0x010: resta fermo finché il master non manda un 0x030 con
 *   REARM a 1 ed ENABLE a 0 (riarmo), poi riparte col primo 0x030 con
 *   ENABLE a 1;
 * - il 0x030 ha ENABLE a 0;
 * - non arriva un 0x030 da CAN_G40_CMD_TIMEOUT_MS.
 *
 * 0x050 parte subito dopo ogni 0x030 (così l'H7 misura l'andata e ritorno)
 * e comunque ogni CAN_G40_STATUS_PERIOD_MS se i comandi non arrivano.
 * I contatori si guardano col debugger (Live Watch) su g_can_g40_stats.
 */
#ifndef CAN_G40_H
#define CAN_G40_H

#include <stdint.h>
#include "can_comm.h"

#define CAN_G40_CMD_TIMEOUT_MS     200u
#define CAN_G40_STATUS_PERIOD_MS   20u

/* 1 = test a coppie Ping-Pong (risposta 0x050 su 0x030 valido + LED PA5 + USART2); 0 = controllo motori */
#ifndef CAN_PAIR_TEST_MODE
#define CAN_PAIR_TEST_MODE         1
#endif

typedef struct
{
  CanSeqTrack stop;        /**< 0x010 */
  CanSeqTrack motor_cmd;   /**< 0x030 */
  uint32_t tx_ok;
  uint32_t tx_fail;        /**< coda di invio piena */
  uint32_t rx_other;       /**< ID o lunghezze non previsti */
  uint32_t crc_err;        /**< 0x010 / 0x030 con CRC sbagliato */
  uint32_t timeouts;       /**< volte in cui i comandi sono scaduti */
  uint32_t bus_off;        /**< volte in cui il CAN si è bloccato ed è ripartito */
  uint8_t  tec;            /**< errori in trasmissione (0 = tutto ok) */
  uint8_t  rec;            /**< errori in ricezione (0 = tutto ok) */
  uint8_t  flag;           /**< CAN_MST_FLAG_* attuali (B4 di 0x050) */
} CanG40Stats;

extern volatile CanG40Stats g_can_g40_stats;

/** Da chiamare dopo MX_FDCAN2_Init(). */
void CanG40_Init(void);

/**
 * @brief Da chiamare ogni 10 ms, prima del PI.
 *
 * Legge i frame arrivati, controlla il timeout e manda 0x050 con le
 * velocità misurate passate qui [impulsi/s].
 */
void CanG40_Poll(uint32_t now_ms, float vel_sx, float vel_dx);

/** Riferimenti da usare nel PI [impulsi/s], 0 se fermo. */
float CanG40_RefSx(void);
float CanG40_RefDx(void);

/** 1 se i motori possono girare (ENABLE, niente stop, niente timeout). */
uint8_t CanG40_MotorsEnabled(void);

#endif /* CAN_G40_H */
