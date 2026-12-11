/**
 * @file    can_g40.c
 * @brief   CAN della G40 motori (vedi can_g40.h).
 */
#include "can_g40.h"
#include "fdcan.h"

volatile CanG40Stats g_can_g40_stats;

static float    s_ref_sx;
static float    s_ref_dx;
static uint8_t  s_stop;          /* 1 dopo uno 0x010, fino al riarmo (REARM) */
static uint8_t  s_enable;        /* ENABLE dell'ultimo 0x030 accettato */
static uint8_t  s_timeout = 1u;  /* all'avvio nessun comando: fermo */
static uint8_t  s_cmd_seen;
static uint32_t s_last_cmd_ms;
static uint32_t s_last_status_ms;
static uint8_t  s_echo;          /* seq dell'ultimo 0x030 */
static uint8_t  s_seq;           /* seq del nostro 0x050 */

/**
 * @brief Avvia FDCAN2 con il filtro.
 *
 * Il filtro 0 fa passare solo 0x010 e 0x030 nella FIFO0 (che ha solo 3
 * posti): tutto il resto del bus viene scartato dall'hardware.
 * Serve "Std Filters Nbr" >= 1 in CubeMX; se è 0 il filtro non esiste e
 * si prendono tutti i frame standard, poi decide il codice guardando l'ID.
 */
static void can_g40_start(void)
{
  FDCAN_FilterTypeDef f = {0};
  uint32_t non_matching = FDCAN_ACCEPT_IN_RX_FIFO0;

  if (hfdcan2.Init.StdFiltersNbr > 0u)
  {
    f.IdType       = FDCAN_STANDARD_ID;
    f.FilterIndex  = 0u;
    f.FilterType   = FDCAN_FILTER_DUAL;
    f.FilterConfig = FDCAN_FILTER_TO_RXFIFO0;
    f.FilterID1    = CAN_ID_STOP;
    f.FilterID2    = CAN_ID_MOTOR_CMD;
    if (HAL_FDCAN_ConfigFilter(&hfdcan2, &f) != HAL_OK)
    {
      Error_Handler();
    }
    non_matching = FDCAN_REJECT;
  }
  if (HAL_FDCAN_ConfigGlobalFilter(&hfdcan2, non_matching, FDCAN_REJECT,
                                   FDCAN_REJECT_REMOTE, FDCAN_REJECT_REMOTE) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_FDCAN_Start(&hfdcan2) != HAL_OK)
  {
    Error_Handler();
  }
}

void CanG40_Init(void)
{
  can_g40_start();
  s_last_status_ms = HAL_GetTick();
}

static void motors_off(void)
{
  s_ref_sx = 0.0f;
  s_ref_dx = 0.0f;
}

static void handle_cmd(const uint8_t data[8], uint32_t now_ms)
{
  CanMotorCmd c;

  can_comm_unpack_motor_cmd(data, &c);
  s_last_cmd_ms = now_ms;
  s_cmd_seen = 1u;
  s_echo = can_comm_seq(data);

  if ((c.flag & CAN_CMD_FLAG_ENABLE) == 0u)
  {
    if ((c.flag & CAN_CMD_FLAG_REARM) != 0u)
    {
      s_stop = 0u;    /* riarmo esplicito del master */
    }
    s_enable = 0u;
    motors_off();
  }
  else if (s_stop != 0u)
  {
    s_enable = 0u;    /* stop attivo: ignora finché non c'è il riarmo */
    motors_off();
  }
  else
  {
    s_enable = 1u;
    s_ref_sx = (float)c.v_sx;
    s_ref_dx = (float)c.v_dx;
  }
}

/* Ritorna 1 se è arrivato almeno un 0x030. */
static uint8_t can_g40_receive(uint32_t now_ms)
{
  FDCAN_RxHeaderTypeDef hdr;
  uint8_t data[CAN_COMM_DLC];
  uint8_t got_cmd = 0u;

  while (HAL_FDCAN_GetRxFifoFillLevel(&hfdcan2, FDCAN_RX_FIFO0) > 0u)
  {
    if (HAL_FDCAN_GetRxMessage(&hfdcan2, FDCAN_RX_FIFO0, &hdr, data) != HAL_OK)
    {
      break;
    }
    if ((hdr.IdType != FDCAN_STANDARD_ID) || (hdr.DataLength != FDCAN_DLC_BYTES_8))
    {
      g_can_g40_stats.rx_other++;
      continue;
    }
    switch (hdr.Identifier)
    {
      case CAN_ID_STOP:
        /* Anche con CRC sbagliato lo stop si applica: fermarsi è sempre sicuro */
        if (can_comm_crc_ok(CAN_ID_STOP, data) == 0u)
        {
          g_can_g40_stats.crc_err++;
        }
        can_seq_update((CanSeqTrack *)&g_can_g40_stats.stop, can_comm_seq(data));
        s_stop = 1u;
        s_enable = 0u;
        motors_off();
        break;
      case CAN_ID_MOTOR_CMD:
        if (can_comm_crc_ok(CAN_ID_MOTOR_CMD, data) == 0u)
        {
          g_can_g40_stats.crc_err++;   /* scartato: se continua scatta il timeout */
          break;
        }
        can_seq_update((CanSeqTrack *)&g_can_g40_stats.motor_cmd, can_comm_seq(data));
        handle_cmd(data, now_ms);
        got_cmd = 1u;
        break;
      default:
        g_can_g40_stats.rx_other++;
        break;
    }
  }
  return got_cmd;
}

static void check_timeout(uint32_t now_ms)
{
  if ((s_cmd_seen == 0u) || ((now_ms - s_last_cmd_ms) >= CAN_G40_CMD_TIMEOUT_MS))
  {
    if (s_timeout == 0u)
    {
      g_can_g40_stats.timeouts++;
    }
    s_timeout = 1u;
    s_enable = 0u;
    motors_off();
  }
  else
  {
    s_timeout = 0u;
  }
}

/* Velocità in impulsi/s arrotondata e limitata a int16 */
static int16_t to_i16(float v)
{
  v += (v >= 0.0f) ? 0.5f : -0.5f;
  if (v > 32767.0f)  { v = 32767.0f; }
  if (v < -32768.0f) { v = -32768.0f; }
  return (int16_t)v;
}

static void can_g40_send_status(float vel_sx, float vel_dx)
{
  FDCAN_TxHeaderTypeDef hdr = {0};
  uint8_t data[CAN_COMM_DLC];
  CanMotorStatus st;

  st.vel_sx = to_i16(vel_sx);
  st.vel_dx = to_i16(vel_dx);
  st.flag   = g_can_g40_stats.flag;
  st.echo   = s_echo;
  can_comm_pack_motor_status(data, &st, s_seq);

  hdr.Identifier          = CAN_ID_MOTOR_STATUS;
  hdr.IdType              = FDCAN_STANDARD_ID;
  hdr.TxFrameType         = FDCAN_DATA_FRAME;
  hdr.DataLength          = FDCAN_DLC_BYTES_8;
  hdr.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
  hdr.BitRateSwitch       = FDCAN_BRS_OFF;
  hdr.FDFormat            = FDCAN_CLASSIC_CAN;
  hdr.TxEventFifoControl  = FDCAN_NO_TX_EVENTS;
  hdr.MessageMarker       = 0u;

  if ((HAL_FDCAN_GetTxFifoFreeLevel(&hfdcan2) > 0u) &&
      (HAL_FDCAN_AddMessageToTxFifoQ(&hfdcan2, &hdr, data) == HAL_OK))
  {
    g_can_g40_stats.tx_ok++;
  }
  else
  {
    g_can_g40_stats.tx_fail++;
  }
  s_seq++;  /* avanza anche se l'invio fallisce: il ricevente vede la perdita */
}

/* Come nel G4: legge TEC/REC e riavvia il CAN dopo un bus-off. */
static void can_g40_check_errors(void)
{
  FDCAN_ErrorCountersTypeDef ec;
  FDCAN_ProtocolStatusTypeDef ps;

  if (HAL_FDCAN_GetErrorCounters(&hfdcan2, &ec) == HAL_OK)
  {
    g_can_g40_stats.tec = (uint8_t)ec.TxErrorCnt;
    g_can_g40_stats.rec = (uint8_t)ec.RxErrorCnt;
  }
  if ((HAL_FDCAN_GetProtocolStatus(&hfdcan2, &ps) == HAL_OK) && (ps.BusOff != 0u))
  {
    g_can_g40_stats.bus_off++;   /* sale a ogni giro finché il bus resta in errore */
    if (HAL_FDCAN_Stop(&hfdcan2) == HAL_OK)
    {
      can_g40_start();
    }
  }
}

void CanG40_Poll(uint32_t now_ms, float vel_sx, float vel_dx)
{
  uint8_t got_cmd = can_g40_receive(now_ms);
  uint8_t flag = 0u;

  check_timeout(now_ms);

  if ((s_enable != 0u) && (s_stop == 0u) && (s_timeout == 0u)) { flag |= CAN_MST_FLAG_ENABLE; }
  if (s_stop != 0u)    { flag |= CAN_MST_FLAG_STOP; }
  if (s_timeout != 0u) { flag |= CAN_MST_FLAG_TIMEOUT; }
  g_can_g40_stats.flag = flag;

  if ((got_cmd != 0u) || ((now_ms - s_last_status_ms) >= CAN_G40_STATUS_PERIOD_MS))
  {
    s_last_status_ms = now_ms;
    can_g40_send_status(vel_sx, vel_dx);
  }
  can_g40_check_errors();
}

float CanG40_RefSx(void)
{
  return s_ref_sx;
}

float CanG40_RefDx(void)
{
  return s_ref_dx;
}

uint8_t CanG40_MotorsEnabled(void)
{
  return ((s_enable != 0u) && (s_stop == 0u) && (s_timeout == 0u)) ? 1u : 0u;
}
