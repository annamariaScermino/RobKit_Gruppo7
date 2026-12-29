/**
 * @file    mcp2515.h
 * @brief   Driver minimo del controller CAN MCP2515 (modulo HW-184) su SPI5.
 *
 * CAN classico a 500 kbit/s, solo ID standard da 8 byte.
 * CS su PD10 (CAN_CS), INT su PB14 (CAN_INT, attivo basso).
 */
#ifndef MCP2515_H
#define MCP2515_H

#include <stdint.h>

/** Quarzo del modulo HW-184: leggerlo sul componente (di solito 8 MHz). */
#define MCP2515_OSC_HZ  8000000u

#define MCP2515_OK      0
#define MCP2515_ERR    (-1)

/** Errori letti dal registro EFLG. */
#define MCP2515_EFLG_RX1OVR  0x80u
#define MCP2515_EFLG_RX0OVR  0x40u
#define MCP2515_EFLG_TXBO    0x20u   /**< bus-off */

/** Flag di stato letti dal registro TXBnCTRL. */
#define MCP2515_TXB_ABTF     0x40u   /**< messaggio annullato */
#define MCP2515_TXB_MLOA     0x20u   /**< arbitraggio perso */
#define MCP2515_TXB_TXERR    0x10u   /**< errore di trasmissione sul bus */
#define MCP2515_TXB_TXREQ    0x08u   /**< trasmissione pendente */

/**
 * @brief Reset e configurazione: 500 kbit/s, accetta tutti i frame.
 * @param loopback 1 = modo loopback (prova della scheda da sola), 0 = normale
 */
int mcp2515_init(uint8_t loopback);

/**
 * @brief Mette in coda un frame da 8 byte nel buffer di trasmissione txb (0, 1 o 2).
 * @return MCP2515_OK, oppure MCP2515_ERR se il buffer sta ancora trasmettendo
 *         il frame precedente o la SPI fallisce.
 */
int mcp2515_send(uint8_t txb, uint16_t id, const uint8_t data[8]);

/**
 * @brief Legge il registro di controllo TXBnCTRL (txb = 0, 1 o 2).
 */
int mcp2515_tx_status(uint8_t txb, uint8_t *ctrl);

/**
 * @brief Annulla eventuali trasmissioni pendenti sul buffer txb (azzera TXREQ).
 */
int mcp2515_tx_abort(uint8_t txb);

/**
 * @brief Legge un frame ricevuto, se c'è.
 * @return 1 frame letto, 0 nessun frame, MCP2515_ERR errore SPI.
 *         dlc vale 0xFF per frame estesi o remote (da ignorare).
 */
int mcp2515_receive(uint16_t *id, uint8_t *dlc, uint8_t data[8]);

/** Contatori di errore e flag EFLG. Azzera i flag di overflow. */
int mcp2515_errors(uint8_t *tec, uint8_t *rec, uint8_t *eflg);

/** 1 se il pin INT è basso (c'è qualcosa da leggere). */
uint8_t mcp2515_int_active(void);

#endif /* MCP2515_H */
