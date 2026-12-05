/**
 * @file    uart_frame.c
 * @brief   Trama UART tra ESP32 e G0 (vedi uart_frame.h).
 */
#include "uart_frame.h"

enum
{
  ST_SOF = 0,
  ST_ID,
  ST_SEQ,
  ST_LEN,
  ST_PAYLOAD,
  ST_CRC
};

uint8_t uart_frame_encode(uint8_t out[UART_FRAME_MAX], const UartFrame *f)
{
  uint8_t n = 0u;
  uint8_t i;

  if (f->len > UART_MAX_PAYLOAD)
  {
    return 0u;
  }
  out[n++] = UART_SOF;
  out[n++] = f->id;
  out[n++] = f->seq;
  out[n++] = f->len;
  for (i = 0u; i < f->len; i++)
  {
    out[n++] = f->payload[i];
  }
  out[n++] = 0u;  /* CRC: riservato */
  return n;
}

void uart_parser_reset(UartParser *p)
{
  p->state = ST_SOF;
  p->idx = 0u;
}

int uart_parser_idle(const UartParser *p)
{
  return (p->state == ST_SOF) ? 1 : 0;
}

/**
 * @brief Riconosce la trama un byte alla volta.
 *
 * Il parser aspetta 0xAA, poi legge ID, SEQ, LEN, i LEN byte di payload
 * e il CRC. Se qualcosa non torna (byte prima di 0xAA, LEN > 8) scarta
 * e torna ad aspettare 0xAA: così si riaggancia da solo dopo un disturbo,
 * per esempio i caratteri che l'ESP32 stampa sulla UART all'accensione.
 */
int uart_parser_feed(UartParser *p, uint8_t b)
{
  switch (p->state)
  {
    case ST_SOF:
      if (b != UART_SOF)
      {
        return -1;
      }
      p->state = ST_ID;
      return 0;

    case ST_ID:
      p->frame.id = b;
      p->state = ST_SEQ;
      return 0;

    case ST_SEQ:
      p->frame.seq = b;
      p->state = ST_LEN;
      return 0;

    case ST_LEN:
      if (b > UART_MAX_PAYLOAD)
      {
        uart_parser_reset(p);
        return -1;
      }
      p->frame.len = b;
      p->idx = 0u;
      p->state = (b == 0u) ? ST_CRC : ST_PAYLOAD;
      return 0;

    case ST_PAYLOAD:
      p->frame.payload[p->idx++] = b;
      if (p->idx >= p->frame.len)
      {
        p->state = ST_CRC;
      }
      return 0;

    case ST_CRC:
    default:
      /* CRC riservato: per ora non si controlla */
      uart_parser_reset(p);
      return 1;
  }
}
