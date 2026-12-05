/**
 * @file    uart_frame.h
 * @brief   Trama UART tra ESP32 e G0: [0xAA][ID][SEQ][LEN][payload 0-8][CRC].
 *          Non usa librerie della scheda, così si prova anche sul PC.
 *
 * Il byte CRC per ora vale 0 e in ricezione non viene controllato:
 * lo riempirà il compito sull'algoritmo CRC.
 */
#ifndef UART_FRAME_H
#define UART_FRAME_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define UART_SOF            0xAAu
#define UART_ID_KEEPALIVE   0x00u   /**< trama vuota ogni 20 ms: "l'ESP32 è viva" */
#define UART_MAX_PAYLOAD    8u
#define UART_FRAME_MAX      13u     /**< 4 byte di testa + 8 di payload + 1 CRC */

typedef struct
{
  uint8_t id;     /**< 8 bit bassi dell'ID CAN (0x10, 0x30, 0x50) o 0x00 */
  uint8_t seq;    /**< contatore delle trame di chi trasmette sulla UART */
  uint8_t len;
  uint8_t payload[UART_MAX_PAYLOAD];
} UartFrame;

/** Stato del parser in ricezione. */
typedef struct
{
  uint8_t   state;
  uint8_t   idx;
  UartFrame frame;  /**< ultima trama completa */
} UartParser;

/** Scrive la trama in out. Ritorna quanti byte ha scritto, 0 se len > 8. */
uint8_t uart_frame_encode(uint8_t out[UART_FRAME_MAX], const UartFrame *f);

void uart_parser_reset(UartParser *p);

/**
 * @brief Passa al parser un byte ricevuto.
 * @return 1 trama completa (in p->frame), 0 serve altro, -1 byte scartato.
 */
int uart_parser_feed(UartParser *p, uint8_t b);

/** 1 se il parser aspetta l'inizio di una trama, 0 se ne sta leggendo una. */
int uart_parser_idle(const UartParser *p);

#ifdef __cplusplus
}
#endif

#endif /* UART_FRAME_H */
