/**
 * @file    fsm_logic.c
 * @brief   G0: macchina a stati della comunicazione UART con l'ESP32.
 *
 *   ST_INIT --ok--> ST_RUN --errore UART--> ST_RX_RESTART --ok--> ST_RUN
 *      |                                         |
 *      +--errore--> ST_ERROR <-------------------+
 *                     |
 *                     +--dopo 100 ms--> ST_INIT
 *
 * La ricezione è a interrupt con "ricevi fino a linea inattiva"
 * (HAL_UARTEx_ReceiveToIdle_IT): quando l'ESP32 smette di trasmettere per
 * un carattere la HAL chiama HAL_UARTEx_RxEventCallback con i byte arrivati.
 * La specifica chiede DMA circolare + IDLE: per il DMA serve aggiungere il
 * canale USART1_RX in CubeMX; poi basta cambiare _IT in _DMA in start_rx().
 */
#include "fsm_logic.h"
#include "usart.h"
#include "uart_frame.h"

#define ST_INIT        0x00u
#define ST_RUN         0x01u
#define ST_RX_RESTART  0x02u
#define ST_ERROR       0x03u

#define RX_BUF_SIZE        32u
#define ERROR_RETRY_MS     100u
#define TX_TIMEOUT_MS      5u

#define UART_ID_STOP       0x10u
#define UART_ID_CMD        ((uint8_t)CAN_ID_MOTOR_CMD)   /* 0x30 */
#define UART_ID_STATUS     ((uint8_t)CAN_ID_G0_STATUS)   /* 0x50 */
#define B_ECHO             5u   /* nella risposta: seq del comando a cui si risponde */
#define B_SEQ              6u

volatile G0CommStats g_g0_stats;

static uint8_t    state;
static uint32_t   error_since_ms;
static uint8_t    rx_buf[RX_BUF_SIZE];
static UartParser parser;
static uint8_t    uart_seq;    /* seq delle trame UART inviate */
static uint8_t    status_seq;  /* seq del payload 0x050 */

/* scritte negli interrupt, lette dalla macchina a stati */
static volatile uint8_t reply_pending;
static volatile uint8_t reply_echo;
static volatile uint8_t rx_restart;

static uint8_t start_rx(void)
{
  uart_parser_reset(&parser);
  return (HAL_UARTEx_ReceiveToIdle_IT(&huart1, rx_buf, RX_BUF_SIZE) == HAL_OK) ? 1u : 0u;
}

/* Chiamata dall'interrupt per ogni trama completa. */
static void handle_frame(const UartFrame *f)
{
  if (f->id == UART_ID_KEEPALIVE)
  {
    g_g0_stats.keepalive++;
  }
  else if ((f->id == UART_ID_CMD) && (f->len == CAN_COMM_DLC))
  {
    can_seq_update((CanSeqTrack *)&g_g0_stats.cmd, can_comm_seq(f->payload));
    if (reply_pending != 0u)
    {
      g_g0_stats.reply_overrun++;
    }
    reply_echo = can_comm_seq(f->payload);
    reply_pending = 1u;
  }
  else if (f->id == UART_ID_STOP)
  {
    g_g0_stats.stop++;
  }
  else
  {
    g_g0_stats.other++;
  }
}

/**
 * @brief La HAL la chiama quando la linea si ferma (fine trama) o il buffer è pieno.
 *
 * Ogni byte passa al parser. Se la linea si è fermata a metà trama, quella
 * trama è troncata: si scarta. Poi si riarma subito la ricezione.
 */
void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t size)
{
  uint16_t i;

  if (huart->Instance != USART1)
  {
    return;
  }
  for (i = 0u; i < size; i++)
  {
    int r = uart_parser_feed(&parser, rx_buf[i]);
    if (r < 0)
    {
      g_g0_stats.discarded++;
    }
    else if (r > 0)
    {
      handle_frame(&parser.frame);
    }
  }
  if ((HAL_UARTEx_GetRxEventType(huart) == HAL_UART_RXEVENT_IDLE) && (uart_parser_idle(&parser) == 0))
  {
    g_g0_stats.discarded++;
    uart_parser_reset(&parser);
  }
  if (HAL_UARTEx_ReceiveToIdle_IT(&huart1, rx_buf, RX_BUF_SIZE) != HAL_OK)
  {
    rx_restart = 1u;
  }
}

/**
 * @brief Errori della UART (parità, frame, rumore, overrun).
 *
 * Con l'overrun la HAL interrompe la ricezione: la macchina a stati la riavvia.
 */
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
  if (huart->Instance != USART1)
  {
    return;
  }
  if ((huart->ErrorCode & HAL_UART_ERROR_PE) != 0u)  { g_g0_stats.err_parity++; }
  if ((huart->ErrorCode & HAL_UART_ERROR_FE) != 0u)  { g_g0_stats.err_frame++; }
  if ((huart->ErrorCode & HAL_UART_ERROR_NE) != 0u)  { g_g0_stats.err_noise++; }
  if ((huart->ErrorCode & HAL_UART_ERROR_ORE) != 0u) { g_g0_stats.err_overrun++; }
  if (huart->RxState == HAL_UART_STATE_READY)
  {
    rx_restart = 1u;
  }
}

/* Risposta 0x50: B5 = seq del comando ricevuto, B6 = seq della risposta, il resto 0. */
static void send_reply(uint8_t echo)
{
  UartFrame f = {0};
  uint8_t buf[UART_FRAME_MAX];
  uint8_t n;

  f.id = UART_ID_STATUS;
  f.seq = uart_seq++;
  f.len = CAN_COMM_DLC;
  f.payload[B_ECHO] = echo;
  f.payload[B_SEQ] = status_seq++;
  n = uart_frame_encode(buf, &f);

  if (HAL_UART_Transmit(&huart1, buf, n, TX_TIMEOUT_MS) == HAL_OK)
  {
    g_g0_stats.tx_replies++;
  }
  else
  {
    g_g0_stats.tx_fail++;
  }
}

void fsm_logic_init(void)
{
  state = ST_INIT;
}

void fsm_logic(void)
{
  uint8_t echo;

  switch (state)
  {
    case ST_INIT:
      rx_restart = 0u;
      reply_pending = 0u;
      if (start_rx() != 0u)
      {
        state = ST_RUN;
      }
      else
      {
        error_since_ms = HAL_GetTick();
        state = ST_ERROR;
      }
      break;

    case ST_RUN:
      if (rx_restart != 0u)
      {
        state = ST_RX_RESTART;
        break;
      }
      if (reply_pending != 0u)
      {
        /* lettura e azzeramento senza che l'interrupt si infili in mezzo */
        __disable_irq();
        echo = reply_echo;
        reply_pending = 0u;
        __enable_irq();
        send_reply(echo);
      }
      break;

    case ST_RX_RESTART:
      g_g0_stats.rx_restarts++;
      rx_restart = 0u;
      (void)HAL_UART_AbortReceive(&huart1);
      if (start_rx() != 0u)
      {
        state = ST_RUN;
      }
      else
      {
        error_since_ms = HAL_GetTick();
        state = ST_ERROR;
      }
      break;

    case ST_ERROR:
    default:
      if ((HAL_GetTick() - error_since_ms) >= ERROR_RETRY_MS)
      {
        state = ST_INIT;
      }
      break;
  }
}
