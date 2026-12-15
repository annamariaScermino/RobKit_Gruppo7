/**
 * @file    sabertooth.h
 * @brief   Sabertooth 2x12 in Packetized Serial su LPUART1 (PC1 TX, 38400 8N1).
 *
 * Ogni pacchetto è di 4 byte: indirizzo, comando, dato, checksum,
 * con checksum = (indirizzo + comando + dato) & 0x7F.
 *
 * All'accensione, senza bloccare il ciclo da 10 ms (CAN ed encoder vanno):
 * - aspetta SABERTOOTH_BOOT_MS che il Sabertooth sia partito e manda 0xAA
 *   (autobaud), poi aspetta SABERTOOTH_AUTOBAUD_WAIT_MS;
 * - ferma i motori e imposta il timeout seriale del Sabertooth: se la G40
 *   smette di mandare comandi (blocco, reset, filo staccato) i motori si
 *   fermano da soli.
 * Ogni SABERTOOTH_SETTINGS_MS rimanda 0xAA e il timeout, così il Sabertooth
 * riparte anche se si è riavviato da solo.
 *
 * DIP switch del Sabertooth: 1 e 2 OFF (Packetized Serial), 3 secondo la
 * batteria (OFF = taglio litio attivo), 4, 5 e 6 ON (indirizzo 128).
 *
 * M1 (M1A/M1B) = motore destro, M2 (M2A/M2B) = motore sinistro.
 * I contatori si guardano col debugger (Live Watch) su g_sabertooth_stats.
 */
#ifndef SABERTOOTH_H
#define SABERTOOTH_H

#include <stdint.h>

#define SABERTOOTH_ADDRESS          128u  /* DIP 4, 5, 6 ON */
#define SABERTOOTH_BOOT_MS          1500u /* tempo di avvio prima dell'autobaud */
#define SABERTOOTH_AUTOBAUD_WAIT_MS 500u  /* attesa dopo 0xAA */
#define SABERTOOTH_AUTOBAUD_BYTE    0xAAu
#define SABERTOOTH_TIMEOUT_100MS    2u    /* timeout seriale: 2 x 100 ms = 200 ms */
#define SABERTOOTH_SETTINGS_MS      1000u /* ogni quanto rimandare il timeout */
#define SABERTOOTH_UART_TIMEOUT_MS  5u

/* Comandi Packetized Serial (manuale Sabertooth 2x12) */
#define SABERTOOTH_CMD_M1_FORWARD   0u
#define SABERTOOTH_CMD_M1_BACKWARD  1u
#define SABERTOOTH_CMD_M2_FORWARD   4u
#define SABERTOOTH_CMD_M2_BACKWARD  5u
#define SABERTOOTH_CMD_SERIAL_TIMEOUT 14u

#define SABERTOOTH_PACKET_LEN       4u

typedef struct
{
  uint32_t packets;   /**< pacchetti mandati */
  uint32_t tx_err;    /**< HAL_UART_Transmit non andato a buon fine */
  uint8_t  ready;     /**< 1 dopo autobaud e timeout impostato */
} SabertoothStats;

extern volatile SabertoothStats g_sabertooth_stats;

/** Riempie out[4] con il pacchetto; ritorna il checksum. */
uint8_t Sabertooth_BuildPacket(uint8_t address, uint8_t command, uint8_t data,
                               uint8_t out[SABERTOOTH_PACKET_LEN]);

/** Da -100..100 % a comando avanti/indietro e dato 0..127 per il motore 1 o 2. */
void Sabertooth_DutyToCommand(uint8_t motor, float duty,
                              uint8_t *command, uint8_t *data);

/** Fa ripartire la sequenza di avvio (non bloccante): chiamare dopo MX_LPUART1_UART_Init. */
void Sabertooth_Init(void);

/** Da chiamare ogni ciclo: porta avanti l'avvio, poi comanda i due motori (-100..100 %). */
void Sabertooth_Drive(float duty_sx, float duty_dx);

/** Ferma tutti e due i motori (anche da Error_Handler). */
void Sabertooth_StopAll(void);

#endif /* SABERTOOTH_H */
