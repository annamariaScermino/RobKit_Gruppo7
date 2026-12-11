/**
 * @file    fsm_logic.c
 * @brief   H7: macchina a stati della comunicazione CAN (vedi fsm_logic.h).
 *
 *   ST_INIT --ok--> ST_RUN --errore SPI--> ST_ERROR --dopo 100 ms--> ST_INIT
 *      |                                      ^
 *      +--errore------------------------------+
 *
 * Il bus-off dell'MCP2515 non ha uno stato: il chip riparte da solo dopo
 * 128 x 11 bit recessivi, qui lo si conta soltanto.
 */
#include "fsm_logic.h"
#include "main.h"
#include "mcp2515.h"

#define ST_INIT   0x00u
#define ST_RUN    0x01u
#define ST_ERROR  0x02u

#define PERIOD_MS        20u
#define ERROR_RETRY_MS   100u
#define H7_MODE_INIT     0x00u
#define MASTER_ID_H7     0x01u
#define TXB_HB           0u    /* buffer di trasmissione dell'heartbeat */
#define TXB_CMD          1u    /* buffer di trasmissione del comando */
#define MAX_RX_PER_STEP  8u

#ifdef CAN_H7_LOOPBACK
#define LOOPBACK 1u
#else
#define LOOPBACK 0u
#endif

volatile H7CommStats g_h7_stats;

static uint8_t  state;
static uint32_t last_tx_ms;
static uint32_t error_since_ms;
static uint8_t  k;
static uint8_t  hb_seq;
static uint8_t  cmd_seq;
static uint8_t  last_cmd_seq;      /* seq dell'ultimo 0x030 partito */
static uint32_t cmd_sent_cycles;   /* istante di partenza, in cicli di clock */
static uint8_t  bus_off_prev;

/* Contatore di cicli del core (DWT): serve a misurare tempi in microsecondi. */
static void cycle_counter_start(void)
{
  CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
  DWT->LAR = 0xC5ACCE55u;   /* sblocco richiesto sul Cortex-M7 */
  DWT->CYCCNT = 0u;
  DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
}

static void go_error(void)
{
  error_since_ms = HAL_GetTick();
  state = ST_ERROR;
}

static void send_frames(void)
{
  uint8_t data[CAN_COMM_DLC] = {0};
  CanMotorCmd cmd = {0, 0, 0u, MASTER_ID_H7};

  k++;
  can_comm_pack_hb(data, k, hb_seq++, H7_MODE_INIT);
  if (mcp2515_send(TXB_HB, CAN_ID_HB_H7, data) == MCP2515_OK) { g_h7_stats.tx_ok++; }
  else                                                       { g_h7_stats.tx_busy++; }

  /* 0x030 verso la G40: v_sx = v_dx = 0, ENABLE spento, CRC-8 in B7 */
  can_comm_pack_motor_cmd(data, &cmd, cmd_seq);
  if (mcp2515_send(TXB_CMD, CAN_ID_MOTOR_CMD, data) == MCP2515_OK)
  {
    g_h7_stats.tx_ok++;
    last_cmd_seq = cmd_seq;
    cmd_sent_cycles = DWT->CYCCNT;
  }
  else
  {
    g_h7_stats.tx_busy++;
  }
  cmd_seq++;
}

/* Tempo tra la partenza del 0x030 e la risposta 0x050 con la stessa eco. */
static void measure_rtt(uint8_t echo)
{
  uint32_t us;

  if (echo != last_cmd_seq)
  {
    g_h7_stats.rtt_mismatch++;
    return;
  }
  us = (DWT->CYCCNT - cmd_sent_cycles) / (SystemCoreClock / 1000000u);
  if ((g_h7_stats.rtt_count == 0u) || (us < g_h7_stats.rtt_min_us)) { g_h7_stats.rtt_min_us = us; }
  if (us > g_h7_stats.rtt_max_us)                                   { g_h7_stats.rtt_max_us = us; }
  g_h7_stats.rtt_sum_us += us;
  g_h7_stats.rtt_count++;
}

/* Ritorna 0 se c'è stato un errore SPI. */
static uint8_t receive_frames(void)
{
  uint16_t id;
  uint8_t dlc;
  uint8_t data[CAN_COMM_DLC];
  uint8_t n;
  int r;

  for (n = 0u; (n < MAX_RX_PER_STEP) && (mcp2515_int_active() != 0u); n++)
  {
    r = mcp2515_receive(&id, &dlc, data);
    if (r < 0)
    {
      return 0u;
    }
    if (r == 0)
    {
      break;
    }
    if (dlc != CAN_COMM_DLC)
    {
      g_h7_stats.rx_other++;
      continue;
    }
    switch (id)
    {
      case CAN_ID_HB_G4:
        can_seq_update((CanSeqTrack *)&g_h7_stats.hb_g4, can_comm_seq(data));
        break;
      case CAN_ID_REMOTE_CMD:
        can_seq_update((CanSeqTrack *)&g_h7_stats.remote, can_comm_seq(data));
        can_comm_unpack_remote(data, (CanRemoteCmd *)&g_h7_stats.remote_last);
        break;
      case CAN_ID_MOTOR_STATUS:
        if (can_comm_crc_ok((uint16_t)id, data) == 0u)
        {
          g_h7_stats.crc_err++;   /* corrotto: scartato */
          break;
        }
        can_seq_update((CanSeqTrack *)&g_h7_stats.motor_st, can_comm_seq(data));
        can_comm_unpack_motor_status(data, (CanMotorStatus *)&g_h7_stats.motor_last);
        measure_rtt(g_h7_stats.motor_last.echo);
        break;
      case CAN_ID_HB_H7:
        can_seq_update((CanSeqTrack *)&g_h7_stats.hb_h7_loop, can_comm_seq(data));
        break;
      default:
        g_h7_stats.rx_other++;
        break;
    }
  }
  return 1u;
}

/* Ritorna 0 se c'è stato un errore SPI. */
static uint8_t check_errors(void)
{
  uint8_t tec, rec, eflg, now_bus_off;

  if (mcp2515_errors(&tec, &rec, &eflg) != MCP2515_OK)
  {
    return 0u;
  }
  g_h7_stats.tec = tec;
  g_h7_stats.rec = rec;
  if ((eflg & (MCP2515_EFLG_RX0OVR | MCP2515_EFLG_RX1OVR)) != 0u)
  {
    g_h7_stats.rx_overflow++;
  }
  now_bus_off = ((eflg & MCP2515_EFLG_TXBO) != 0u) ? 1u : 0u;
  if ((now_bus_off != 0u) && (bus_off_prev == 0u))
  {
    g_h7_stats.bus_off++;
  }
  bus_off_prev = now_bus_off;
  return 1u;
}

void fsm_logic_init(void)
{
  cycle_counter_start();
  state = ST_INIT;
}

void fsm_logic(void)
{
  uint32_t now = HAL_GetTick();

  switch (state)
  {
    case ST_INIT:
      if (mcp2515_init(LOOPBACK) == MCP2515_OK)
      {
        last_tx_ms = now;
        state = ST_RUN;
      }
      else
      {
        g_h7_stats.init_fail++;
        go_error();
      }
      break;

    case ST_RUN:
      if (receive_frames() == 0u)
      {
        g_h7_stats.spi_err++;
        go_error();
        break;
      }
      if ((now - last_tx_ms) >= PERIOD_MS)
      {
        last_tx_ms += PERIOD_MS;
        send_frames();
        if (check_errors() == 0u)
        {
          g_h7_stats.spi_err++;
          go_error();
        }
      }
      break;

    case ST_ERROR:
    default:
      if ((now - error_since_ms) >= ERROR_RETRY_MS)
      {
        state = ST_INIT;
      }
      break;
  }
}
