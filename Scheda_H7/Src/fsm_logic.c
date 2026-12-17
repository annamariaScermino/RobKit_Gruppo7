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
#include "imu_tilt.h"
#include "robokit_accel.h"
#include "main.h"
#include "mcp2515.h"
#include "robokit_navigation.h"
#include "robokit_sensors_test.h"
#include "imu_tilt.h"

#ifdef STM32H725xx
#include "FreeRTOS.h"
#include "task.h"
#define FSM_ENTER_CRIT()  taskENTER_CRITICAL()
#define FSM_EXIT_CRIT()   taskEXIT_CRITICAL()
#else
#define FSM_ENTER_CRIT()  do { } while (0)
#define FSM_EXIT_CRIT()   do { } while (0)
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
#define MAX_RX_PER_STEP  8u

/*
 * Prove al banco (docs/test_can.md). CAN_HW_TEST:
 *   0 normale: 0x030 con v = 0 ed ENABLE spento
 *   1 motori:  ENABLE acceso, gradini di velocità (ruote sollevate!)
 *   2 CRC:     motori come 1, un 0x030 ogni CAN_TEST_BAD_EVERY con B7 sbagliato
 *   3 stop:    motori come 1, uno 0x010 ogni 5 s; ENABLE resta acceso per
 *              0,5 s (la G40 deve restare ferma), poi 100 ms di riarmo
 *   4 timeout: motori come 1, niente 0x030 per 1 s ogni 5 s
 */
#ifndef CAN_HW_TEST
#define CAN_HW_TEST          0
#endif
#define CAN_TEST_V_IMP_S     300     /* velocità di prova [impulsi/s] */
#define CAN_TEST_BAD_EVERY   50u     /* 1 frame corrotto ogni 50 (1 s) */
#define CAN_TEST_CYCLE_MS    5000u
#define CAN_TEST_EVENT_MS    1000u
#define TXB_STOP             2u      /* terzo buffer dell'MCP2515 */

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
static uint8_t  rtt_pending;       /* 1 finché non arriva l'eco dell'ultimo 0x030 */
static uint8_t  stop_seq;
static ImuTilt_Debounce_t s_tilt_flt;

/* Variabile globale per il monitoraggio in Live Expressions (STM32CubeIDE) */
volatile ImuTilt_t g_imu_tilt_dbg;
#if CAN_HW_TEST == 3
static uint8_t  stop_done;
#endif
#if CAN_HW_TEST == 2
static uint8_t  bad_cnt;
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

#if CAN_HW_TEST != 0
/*
 * Riferimenti di prova: 3 s fermo, 3 s avanti, 3 s indietro, 3 s ruote
 * opposte. In 3 e 4 il ciclo è da 5 s: nel secondo finale c'è l'evento.
 * Ritorna 0 se in questo giro lo 0x030 non va mandato (prova 4).
 */
static uint8_t test_cmd(CanMotorCmd *cmd, uint32_t now)
{
  uint32_t phase = (now / 3000u) % 4u;
  uint32_t t = now % CAN_TEST_CYCLE_MS;
  uint8_t data[CAN_COMM_DLC];

  cmd->flag = CAN_CMD_FLAG_ENABLE;
  cmd->v_sx = (phase == 1u) ? CAN_TEST_V_IMP_S : ((phase == 0u) ? 0 : -CAN_TEST_V_IMP_S);
  cmd->v_dx = (phase == 3u) ? CAN_TEST_V_IMP_S : cmd->v_sx;

#if CAN_HW_TEST == 3
  if (t >= (CAN_TEST_CYCLE_MS - CAN_TEST_EVENT_MS))
  {
    if (stop_done == 0u)   /* uno stop solo per ciclo */
    {
      can_comm_pack_stop(data, 0x01u, MASTER_ID_H7, stop_seq++);   /* causa 1 = prova */
      (void)mcp2515_send(TXB_STOP, CAN_ID_STOP, data);
      stop_done = 1u;
    }
    /* primi 0,5 s: ENABLE acceso ma la G40 deve restare ferma (STOP) */
    if ((t >= (CAN_TEST_CYCLE_MS - CAN_TEST_EVENT_MS + 500u)) &&
        (t <  (CAN_TEST_CYCLE_MS - CAN_TEST_EVENT_MS + 600u)))
    {
      cmd->flag = CAN_CMD_FLAG_REARM;   /* riarmo: REARM, ENABLE spento, 100 ms */
    }
  }
  else
  {
    stop_done = 0u;
  }
#elif CAN_HW_TEST == 4
  if (t >= (CAN_TEST_CYCLE_MS - CAN_TEST_EVENT_MS))
  {
    return 0u;
  }
#endif
  (void)data;
  (void)t;
  return 1u;
}
#endif

static void send_frames(void)
{
  uint8_t data[CAN_COMM_DLC] = {0};
  CanMotorCmd cmd = {0, 0, 0u, MASTER_ID_H7};
#if CAN_HW_TEST != 0
  if (test_cmd(&cmd, HAL_GetTick()) == 0u)
  {
    k++;
    can_comm_pack_hb(data, k, hb_seq++, H7_MODE_INIT);
    (void)mcp2515_send(TXB_HB, CAN_ID_HB_H7, data);
    return;
  }
#else
  Robokit_Nav_GetMotorCmd(&cmd);
  cmd.master_id = MASTER_ID_H7;

  /* Snapshot atomico da g_h7_sensors (nessuna lettura diretta su I2C1, assi gia' nel frame corpo) */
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
    Robokit_AccelAxes_t axes_mg;
    ImuTilt_t tilt;
    if (Robokit_Accel_Read_mg(&axes_mg) == 0)
    {
      ImuTilt_Update((float)axes_mg.x, (float)axes_mg.y, (float)axes_mg.z, &tilt);
      g_imu_tilt_dbg = tilt;
      if (tilt.state == IMU_TILT_EMERGENCY_STOP)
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
#endif

  k++;
  can_comm_pack_hb(data, k, hb_seq++, H7_MODE_INIT);
  if (mcp2515_send(TXB_HB, CAN_ID_HB_H7, data) == MCP2515_OK) { g_h7_stats.tx_ok++; }
  else                                                       { g_h7_stats.tx_busy++; }

  /* 0x030 verso la G40: v_sx = v_dx = 0, ENABLE spento, CRC-8 in B7 */
  can_comm_pack_motor_cmd(data, &cmd, cmd_seq);
#if CAN_HW_TEST == 2
  if (++bad_cnt >= CAN_TEST_BAD_EVERY)
  {
    bad_cnt = 0u;
    data[CAN_COMM_B_CRC] ^= 0x5Au;   /* CRC sbagliato di proposito */
  }
#endif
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
