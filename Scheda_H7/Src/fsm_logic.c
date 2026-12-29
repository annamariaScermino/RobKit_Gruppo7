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

#if CAN_PAIR_TEST_MODE
#include <stdio.h>
#include <string.h>
#include "usart.h"
#else
#include "robokit_navigation.h"
#include "robokit_sensors_test.h"
#include "robokit_tof_test.h"
#include "imu_tilt.h"
#if defined(STM32H725xx)
#include "FreeRTOS.h"
#include "task.h"
#define FSM_ENTER_CRIT()  taskENTER_CRITICAL()
#define FSM_EXIT_CRIT()   taskEXIT_CRITICAL()
#else
#define FSM_ENTER_CRIT()  do { } while (0)
#define FSM_EXIT_CRIT()   do { } while (0)
#endif
#endif

#define ST_INIT   0x00u
#define ST_RUN    0x01u
#define ST_ERROR  0x02u

#define PERIOD_MS        20u
#define ERROR_RETRY_MS   100u
#define H7_MODE_INIT     0x00u
#define MASTER_ID_H7     0x01u
#define TXB_HB           0u    /* buffer di trasmissione dell'heartbeat */
#define TXB_CMD          1u    /* buffer di trasmissione del comando */
#define TXB_STOP         2u    /* terzo buffer dell'MCP2515 */
#define MAX_RX_PER_STEP  8u

#if CAN_PAIR_TEST_MODE
#define PAIR_TX_PERIOD_MS     500u
#define PAIR_PRINT_PERIOD_MS  1000u
#define PAIR_TX_VERIFY_MS     20u
#define PAIR_RX_ALIVE_MS      1500u
#define PAIR_UART_TIMEOUT_MS  20u
#endif

#ifdef CAN_H7_LOOPBACK
#define LOOPBACK 1u
#else
#define LOOPBACK 0u
#endif

volatile H7CommStats g_h7_stats;
volatile H7CanLiveWatch g_h7_can_live;

static uint8_t  state;
static uint32_t last_tx_ms;
static uint32_t error_since_ms;
static uint8_t  last_cmd_seq;      /* seq dell'ultimo 0x030 partito */
static uint32_t cmd_sent_cycles;   /* istante di partenza, in cicli di clock */
static uint8_t  bus_off_prev;
static uint8_t  rtt_pending;       /* 1 finché non arriva l'eco dell'ultimo 0x030 */

#if CAN_PAIR_TEST_MODE
static uint8_t  pair_seq;
static uint32_t pair_last_print_ms;
static uint32_t pair_tx_sent_ms;
static uint8_t  pair_tx_verify_pending;
static uint8_t  pair_tx_spi_ok;
static uint8_t  pair_tx_bus_ok;
static uint32_t pair_rx_g4_ms;
static uint32_t pair_rx_g40_ms;
static uint32_t pair_rx_esp_ms;
#else
static uint8_t  k;
static uint8_t  hb_seq;
static uint8_t  cmd_seq;
static uint8_t  stop_seq;
static ImuTilt_Debounce_t s_tilt_flt;
/* Variabile globale per il monitoraggio in Live Expressions (STM32CubeIDE) */
volatile ImuTilt_t g_imu_tilt_dbg;
#endif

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

/* Tempo tra la partenza del 0x030 e la risposta 0x050 con la stessa eco. */
static void measure_rtt(uint8_t echo)
{
  uint32_t us;

  if (rtt_pending == 0u)
  {
    return;   /* 0x050 periodico con un'eco già misurata */
  }
  if (echo != last_cmd_seq)
  {
    g_h7_stats.rtt_mismatch++;
    return;
  }
  rtt_pending = 0u;
  us = (DWT->CYCCNT - cmd_sent_cycles) / (SystemCoreClock / 1000000u);
  if ((g_h7_stats.rtt_count == 0u) || (us < g_h7_stats.rtt_min_us)) { g_h7_stats.rtt_min_us = us; }
  if (us > g_h7_stats.rtt_max_us)                                   { g_h7_stats.rtt_max_us = us; }
  g_h7_stats.rtt_sum_us += us;
  g_h7_stats.rtt_count++;
}

/* Ritorna 0 se c'è stato un errore SPI. */
static uint8_t check_errors(void)
{
  uint8_t tec, rec, eflg, now_bus_off;

  if (mcp2515_errors(&tec, &rec, &eflg) != MCP2515_OK)
  {
    return 0u;
  }
  g_h7_stats.tec  = tec;
  g_h7_stats.rec  = rec;
  g_h7_stats.eflg = eflg;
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

#if CAN_PAIR_TEST_MODE

static void pair_uart_print(const char *msg)
{
  size_t len = strlen(msg);
  if (len > 0u)
  {
    (void)HAL_UART_Transmit(&huart3, (uint8_t *)msg, (uint16_t)len, PAIR_UART_TIMEOUT_MS);
  }
}

static void pair_send_frames(uint32_t now)
{
  uint8_t data[CAN_COMM_DLC] = {0};
  uint8_t c0 = 0u;
  uint8_t c1 = 0u;
  CanMotorCmd cmd = {0, 0, 0u, MASTER_ID_H7};
  int r0, r1;

  /* Se un buffer è rimasto bloccato in ritrasmissione (nessun ACK), annulla prima di ricaricare */
  if ((mcp2515_tx_status(TXB_HB, &c0) == MCP2515_OK) && ((c0 & MCP2515_TXB_TXREQ) != 0u))
  {
    (void)mcp2515_tx_abort(TXB_HB);
  }
  if ((mcp2515_tx_status(TXB_CMD, &c1) == MCP2515_OK) && ((c1 & MCP2515_TXB_TXREQ) != 0u))
  {
    (void)mcp2515_tx_abort(TXB_CMD);
  }

  pair_seq++;

  /* 0x020 per G4 ed ESP32 */
  can_comm_pack_hb(data, pair_seq, pair_seq, H7_MODE_INIT);
  r0 = mcp2515_send(TXB_HB, CAN_ID_HB_H7, data);
  if (r0 == MCP2515_OK) { g_h7_stats.tx_ok++; }
  else                  { g_h7_stats.tx_busy++; }

  /* 0x030 con CRC-8 valido per G40 (ENABLE=0, velocità=0) */
  can_comm_pack_motor_cmd(data, &cmd, pair_seq);
  r1 = mcp2515_send(TXB_CMD, CAN_ID_MOTOR_CMD, data);
  if (r1 == MCP2515_OK)
  {
    g_h7_stats.tx_ok++;
    last_cmd_seq = pair_seq;
    cmd_sent_cycles = DWT->CYCCNT;
    rtt_pending = 1u;
  }
  else
  {
    g_h7_stats.tx_busy++;
  }

  pair_tx_spi_ok = ((r0 == MCP2515_OK) && (r1 == MCP2515_OK)) ? 1u : 0u;
  pair_tx_sent_ms = now;
  pair_tx_verify_pending = 1u;
}

static uint8_t pair_verify_tx(void)
{
  uint8_t c0 = 0u;
  uint8_t c1 = 0u;

  if ((check_errors() == 0u) ||
      (mcp2515_tx_status(TXB_HB, &c0) != MCP2515_OK) ||
      (mcp2515_tx_status(TXB_CMD, &c1) != MCP2515_OK))
  {
    pair_tx_bus_ok = 0u;
    return 0u;
  }

  /* Trasmissione riuscita solo se nessun errore bus/ACK: TEC==0, no TXBO, no TXERR/TXREQ pendente */
  if ((pair_tx_spi_ok != 0u) &&
      (g_h7_stats.tec == 0u) &&
      ((g_h7_stats.eflg & MCP2515_EFLG_TXBO) == 0u) &&
      (((c0 | c1) & (MCP2515_TXB_TXERR | MCP2515_TXB_TXREQ)) == 0u))
  {
    pair_tx_bus_ok = 1u;
  }
  else
  {
    pair_tx_bus_ok = 0u;
    if ((c0 & MCP2515_TXB_TXREQ) != 0u) { (void)mcp2515_tx_abort(TXB_HB); }
    if ((c1 & MCP2515_TXB_TXREQ) != 0u) { (void)mcp2515_tx_abort(TXB_CMD); }
  }

  return 1u;
}

static void pair_print_status(uint32_t now)
{
  char buf[128];
  const uint8_t g4_ok  = ((g_h7_stats.hb_g4.seen != 0u) &&
                          ((now - pair_rx_g4_ms) < PAIR_RX_ALIVE_MS)) ? 1u : 0u;
  const uint8_t g40_ok = ((g_h7_stats.motor_st.seen != 0u) &&
                          ((now - pair_rx_g40_ms) < PAIR_RX_ALIVE_MS)) ? 1u : 0u;
  const uint8_t esp_ok = ((g_h7_stats.remote.seen != 0u) &&
                          ((now - pair_rx_esp_ms) < PAIR_RX_ALIVE_MS)) ? 1u : 0u;

  (void)snprintf(buf, sizeof(buf),
                 "[H7] TX %s (seq=%u) | RX: G4=%s, G40=%s, ESP32=%s | TEC=%u REC=%u EFLG=0x%02X\r\n",
                 (pair_tx_bus_ok != 0u) ? "OK" : "ERR",
                 (unsigned)pair_seq,
                 (g4_ok  != 0u) ? "OK" : "NO",
                 (g40_ok != 0u) ? "OK" : "NO",
                 (esp_ok != 0u) ? "OK" : "NO",
                 (unsigned)g_h7_stats.tec,
                 (unsigned)g_h7_stats.rec,
                 (unsigned)g_h7_stats.eflg);
  pair_uart_print(buf);
}

#else

static void send_frames(void)
{
  uint8_t data[CAN_COMM_DLC] = {0};
  CanMotorCmd cmd = {0, 0, 0u, MASTER_ID_H7};

  Robokit_Nav_GetMotorCmd(&cmd);
  cmd.master_id = MASTER_ID_H7;

  /*
   * [LOGICA MIRRORED IN H7_System.slx — vedi NOTE_ALLINEAMENTO_COSA_CAMBIARE.md]
   * Snapshot atomico da g_h7_sensors (IMU tilt) e g_h7_tof (cliff/front_stop):
   * temporaneamente gestita sia qui in C sia in Accel_handler_FSM / TOF_handler_FSM / H7_B2B.
   */
  {
    Robokit_ImuBody_t imu_body;
    uint8_t imu_ready;
    uint8_t tilt_valid;
    uint8_t alarm_flags;

    FSM_ENTER_CRIT();
    imu_body    = g_h7_sensors.imu_body;
    imu_ready   = g_h7_sensors.imu_ready;
    tilt_valid  = g_h7_sensors.tilt_valid;
    alarm_flags = g_h7_sensors.alarm_flags;
    FSM_EXIT_CRIT();

    if (imu_ready != 0u)
    {
      ImuTiltState_t tilt_state = ImuTilt_Step(imu_body.ax_g,
                                               imu_body.ay_g,
                                               imu_body.az_g,
                                               tilt_valid,
                                               &s_tilt_flt);
      g_imu_tilt_dbg = s_tilt_flt.raw;

      if ((tilt_state == IMU_TILT_EMERGENCY_STOP) ||
          ((alarm_flags & H7_SNSR_ALARM_TILT_STOP) != 0u))
      {
        uint8_t stop_data[CAN_COMM_DLC] = {0};
        can_comm_pack_stop(stop_data, 0x02u, MASTER_ID_H7, stop_seq++);
        (void)mcp2515_send(TXB_STOP, CAN_ID_STOP, stop_data);
        cmd.v_sx = 0;
        cmd.v_dx = 0;
        cmd.flag &= (uint8_t)(~CAN_CMD_FLAG_ENABLE);
      }
      else if (tilt_state == IMU_TILT_DYNAMIC_BRAKE)
      {
        cmd.v_sx = 0;
        cmd.v_dx = 0;
        cmd.flag |= CAN_CMD_FLAG_ENABLE;
      }
    }
  }

  /* Snapshot atomico ToF (attivo solo se il sensore VL53L8CX e' inizializzato) */
  {
    uint8_t tof_init_done;
    uint8_t tof_cliff;
    uint8_t tof_front_stop;

    FSM_ENTER_CRIT();
    tof_init_done  = g_h7_tof.init_done;
    tof_cliff      = g_h7_tof.tof_cliff_front_flag;
    tof_front_stop = g_h7_tof.front_stop_flag;
    FSM_EXIT_CRIT();

    if (tof_init_done != 0u)
    {
      if (tof_cliff != 0u)
      {
        uint8_t stop_data[CAN_COMM_DLC] = {0};
        can_comm_pack_stop(stop_data, 0x03u, MASTER_ID_H7, stop_seq++);
        (void)mcp2515_send(TXB_STOP, CAN_ID_STOP, stop_data);
        cmd.v_sx = 0;
        cmd.v_dx = 0;
        cmd.flag &= (uint8_t)(~CAN_CMD_FLAG_ENABLE);
      }
      else if ((tof_front_stop != 0u) && (((int32_t)cmd.v_sx + (int32_t)cmd.v_dx) > 0))
      {
        cmd.v_sx = 0;
        cmd.v_dx = 0;
      }
    }
  }

  k++;
  can_comm_pack_hb(data, k, hb_seq++, H7_MODE_INIT);
  if (mcp2515_send(TXB_HB, CAN_ID_HB_H7, data) == MCP2515_OK) { g_h7_stats.tx_ok++; }
  else                                                       { g_h7_stats.tx_busy++; }

  /* 0x030 verso la G40: CRC-8 in B7 */
  can_comm_pack_motor_cmd(data, &cmd, cmd_seq);
  if (mcp2515_send(TXB_CMD, CAN_ID_MOTOR_CMD, data) == MCP2515_OK)
  {
    g_h7_stats.tx_ok++;
    last_cmd_seq = cmd_seq;
    cmd_sent_cycles = DWT->CYCCNT;
    rtt_pending = 1u;
  }
  else
  {
    g_h7_stats.tx_busy++;
  }
  cmd_seq++;
}

#endif

/* Ritorna 0 se c'è stato un errore SPI. */
static uint8_t receive_frames(uint32_t now)
{
  uint16_t id;
  uint8_t dlc;
  uint8_t data[CAN_COMM_DLC];
  uint8_t n;
  int r;

  (void)now;

  for (n = 0u; n < MAX_RX_PER_STEP; n++)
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
#if CAN_PAIR_TEST_MODE
        pair_rx_g4_ms = now;
        HAL_GPIO_TogglePin(PC7_LED2_GREEN_GPIO_Port, PC7_LED2_GREEN_Pin);
#endif
        break;
      case CAN_ID_REMOTE_CMD:
        can_seq_update((CanSeqTrack *)&g_h7_stats.remote, can_comm_seq(data));
        can_comm_unpack_remote(data, (CanRemoteCmd *)&g_h7_stats.remote_last);
#if CAN_PAIR_TEST_MODE
        pair_rx_esp_ms = now;
        HAL_GPIO_TogglePin(PC7_LED2_GREEN_GPIO_Port, PC7_LED2_GREEN_Pin);
#endif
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
#if CAN_PAIR_TEST_MODE
        pair_rx_g40_ms = now;
        HAL_GPIO_TogglePin(PC7_LED2_GREEN_GPIO_Port, PC7_LED2_GREEN_Pin);
#endif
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

static void update_live_watch(void)
{
  g_h7_can_live.alive_ticks++;
  g_h7_can_live.fsm_state   = state;
  g_h7_can_live.tec         = g_h7_stats.tec;
  g_h7_can_live.rec         = g_h7_stats.rec;
  g_h7_can_live.eflg        = g_h7_stats.eflg;
#if CAN_PAIR_TEST_MODE
  g_h7_can_live.tx_bus_ok   = pair_tx_bus_ok;
#else
  g_h7_can_live.tx_bus_ok   = ((g_h7_stats.tec == 0u) && ((g_h7_stats.eflg & MCP2515_EFLG_TXBO) == 0u)) ? 1u : 0u;
#endif
  g_h7_can_live.init_fail   = g_h7_stats.init_fail;
  g_h7_can_live.spi_err     = g_h7_stats.spi_err;
  g_h7_can_live.bus_off     = g_h7_stats.bus_off;
  g_h7_can_live.tx_ok       = g_h7_stats.tx_ok;
  g_h7_can_live.tx_busy     = g_h7_stats.tx_busy;
  g_h7_can_live.rx_g4_ok    = g_h7_stats.hb_g4.rx_ok;
  g_h7_can_live.rx_g4_lost  = g_h7_stats.hb_g4.rx_lost;
  g_h7_can_live.rx_esp_ok   = g_h7_stats.remote.rx_ok;
  g_h7_can_live.rx_esp_lost = g_h7_stats.remote.rx_lost;
  g_h7_can_live.rx_g40_ok   = g_h7_stats.motor_st.rx_ok;
  g_h7_can_live.rx_g40_lost = g_h7_stats.motor_st.rx_lost;
  g_h7_can_live.crc_err     = g_h7_stats.crc_err;
  g_h7_can_live.rx_overflow = g_h7_stats.rx_overflow;
  g_h7_can_live.rtt_count   = g_h7_stats.rtt_count;
  g_h7_can_live.rtt_max_us  = g_h7_stats.rtt_max_us;
  g_h7_can_live.g40_flag    = g_h7_stats.motor_last.flag;
  g_h7_can_live.esp_link_ok = ((g_h7_stats.remote_last.flag & CAN_REM_FLAG_LINK_OK) != 0u) ? 1u : 0u;
}

void fsm_logic_init(void)
{
  cycle_counter_start();
#if !CAN_PAIR_TEST_MODE
  ImuTilt_DebounceInit(&s_tilt_flt);
#endif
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
#if CAN_PAIR_TEST_MODE
        pair_last_print_ms = now;
        pair_tx_verify_pending = 0u;
        pair_tx_bus_ok = 0u;
        pair_uart_print("[H7] CAN_PAIR_TEST_MODE attivo (MCP2515 500k, SPI5/64)\r\n");
#endif
        state = ST_RUN;
      }
      else
      {
        g_h7_stats.init_fail++;
        go_error();
      }
      break;

    case ST_RUN:
      if (receive_frames(now) == 0u)
      {
        g_h7_stats.spi_err++;
        go_error();
        break;
      }
#if CAN_PAIR_TEST_MODE
      if ((pair_tx_verify_pending != 0u) && ((now - pair_tx_sent_ms) >= PAIR_TX_VERIFY_MS))
      {
        pair_tx_verify_pending = 0u;
        if (pair_verify_tx() == 0u)
        {
          g_h7_stats.spi_err++;
          go_error();
          break;
        }
      }
      if ((now - last_tx_ms) >= PAIR_TX_PERIOD_MS)
      {
        last_tx_ms += PAIR_TX_PERIOD_MS;
        pair_send_frames(now);
      }
      if ((now - pair_last_print_ms) >= PAIR_PRINT_PERIOD_MS)
      {
        pair_last_print_ms += PAIR_PRINT_PERIOD_MS;
        if (check_errors() == 0u)
        {
          g_h7_stats.spi_err++;
          go_error();
          break;
        }
        pair_print_status(now);
      }
#else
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
#endif
      break;

    case ST_ERROR:
    default:
      if ((now - error_since_ms) >= ERROR_RETRY_MS)
      {
        state = ST_INIT;
      }
      break;
  }

  update_live_watch();
}
