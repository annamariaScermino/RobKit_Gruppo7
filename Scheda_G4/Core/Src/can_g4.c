/**
 * @file    can_g4.c
 * @brief   CAN del G4 (vedi can_g4.h).
 */
#include "can_g4.h"
#include "fdcan.h"

#define G4_MODE_INIT               0x00u
#if CAN_PAIR_TEST_MODE
#define CAN_G4_PAIR_ERR_PERIOD_MS  500u
#endif

volatile CanG4Stats g_can_stats;

static uint8_t  s_k;
static uint8_t  s_seq;
static uint32_t s_last_tx_ms;

/**
 * @brief Avvia FDCAN1.
 *
 * In CubeMX non ci sono filtri, quindi con il "filtro globale" si dice:
 * prendi tutti i frame normali (ID standard) e mettili nella FIFO0;
 * poi è il codice a guardare l'ID e decidere cosa farne.
 */
static void can_g4_start(void)
{
  if (HAL_FDCAN_ConfigGlobalFilter(&hfdcan1, FDCAN_ACCEPT_IN_RX_FIFO0, FDCAN_REJECT,
                                   FDCAN_REJECT_REMOTE, FDCAN_REJECT_REMOTE) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_FDCAN_Start(&hfdcan1) != HAL_OK)
  {
    Error_Handler();
  }
}

void CanG4_Init(void)
{
#ifdef CAN_G4_LOOPBACK
  /* Loopback: i frame inviati rientrano subito nel G4, senza fili né altre schede. */
  if (HAL_FDCAN_DeInit(&hfdcan1) != HAL_OK)
  {
    Error_Handler();
  }
  hfdcan1.Init.Mode = FDCAN_MODE_INTERNAL_LOOPBACK;
  if (HAL_FDCAN_Init(&hfdcan1) != HAL_OK)
  {
    Error_Handler();
  }
#endif
  can_g4_start();
#if CAN_PAIR_TEST_MODE
  HAL_GPIO_WritePin(ledGreen_GPIO_Port, ledGreen_Pin, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(ledRed_GPIO_Port, ledRed_Pin, GPIO_PIN_RESET);
#endif
  s_last_tx_ms = HAL_GetTick();
}

static void can_g4_send_heartbeat(void)
{
  FDCAN_TxHeaderTypeDef hdr = {0};
  uint8_t data[CAN_COMM_DLC];

  s_k++;
  can_comm_pack_hb(data, s_k, s_seq, G4_MODE_INIT);

  hdr.Identifier          = CAN_ID_HB_G4;
  hdr.IdType              = FDCAN_STANDARD_ID;
  hdr.TxFrameType         = FDCAN_DATA_FRAME;
  hdr.DataLength          = FDCAN_DLC_BYTES_8;
  hdr.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
  hdr.BitRateSwitch       = FDCAN_BRS_OFF;
  hdr.FDFormat            = FDCAN_CLASSIC_CAN;
  hdr.TxEventFifoControl  = FDCAN_NO_TX_EVENTS;
  hdr.MessageMarker       = 0u;

  if ((HAL_FDCAN_GetTxFifoFreeLevel(&hfdcan1) > 0u) &&
      (HAL_FDCAN_AddMessageToTxFifoQ(&hfdcan1, &hdr, data) == HAL_OK))
  {
    g_can_stats.tx_ok++;
  }
  else
  {
    g_can_stats.tx_fail++;
  }
  s_seq++;  /* avanza anche se l'invio fallisce: il ricevente vede la perdita */
}

static void can_g4_receive(void)
{
  FDCAN_RxHeaderTypeDef hdr;
  uint8_t data[CAN_COMM_DLC];
#if !CAN_PAIR_TEST_MODE
  CanRemoteCmd rem;
  CanMotorStatus mst;
#endif

  while (HAL_FDCAN_GetRxFifoFillLevel(&hfdcan1, FDCAN_RX_FIFO0) > 0u)
  {
    if (HAL_FDCAN_GetRxMessage(&hfdcan1, FDCAN_RX_FIFO0, &hdr, data) != HAL_OK)
    {
      break;
    }
    if (hdr.DataLength != FDCAN_DLC_BYTES_8)
    {
      g_can_stats.rx_other++;
      continue;
    }
#if CAN_PAIR_TEST_MODE
    if (hdr.Identifier == CAN_ID_HB_H7)
    {
      can_seq_update((CanSeqTrack *)&g_can_stats.hb_h7, can_comm_seq(data));
      HAL_GPIO_TogglePin(ledGreen_GPIO_Port, ledGreen_Pin);
      can_g4_send_heartbeat();
    }
    else if (hdr.Identifier == CAN_ID_HB_G4)
    {
      can_seq_update((CanSeqTrack *)&g_can_stats.hb_g4_loop, can_comm_seq(data));
    }
    else
    {
      g_can_stats.rx_other++;
    }
#else
    if (((hdr.Identifier == CAN_ID_STOP) || (hdr.Identifier == CAN_ID_MOTOR_STATUS)) &&
        (can_comm_crc_ok((uint16_t)hdr.Identifier, data) == 0u))
    {
      g_can_stats.crc_err++;   /* frame critico corrotto: scartato */
      continue;
    }
    switch (hdr.Identifier)
    {
      case CAN_ID_STOP:      can_seq_update((CanSeqTrack *)&g_can_stats.stop, can_comm_seq(data)); break;
      case CAN_ID_HB_H7:     can_seq_update((CanSeqTrack *)&g_can_stats.hb_h7, can_comm_seq(data)); break;
      case CAN_ID_MOTOR_CMD: can_seq_update((CanSeqTrack *)&g_can_stats.motor_cmd, can_comm_seq(data)); break;
      case CAN_ID_REMOTE_CMD:
        can_seq_update((CanSeqTrack *)&g_can_stats.remote, can_comm_seq(data));
        can_comm_unpack_remote(data, &rem);
        g_can_stats.remote_flag = rem.flag;
        break;
      case CAN_ID_MOTOR_STATUS:
        can_seq_update((CanSeqTrack *)&g_can_stats.motor_st, can_comm_seq(data));
        can_comm_unpack_motor_status(data, &mst);
        g_can_stats.motor_flag = mst.flag;
        break;
      case CAN_ID_HB_G4:     can_seq_update((CanSeqTrack *)&g_can_stats.hb_g4_loop, can_comm_seq(data)); break;
      default:               g_can_stats.rx_other++; break;
    }
#endif
  }
}

/**
 * @brief Controlla gli errori del CAN.
 *
 * TEC e REC salgono quando sul bus qualcosa non va (fili, resistenze da
 * 120 ohm, nessun'altra scheda accesa). Se gli errori sono troppi il
 * controller va in "bus-off" e smette di trasmettere: qui lo si riavvia.
 */
static void can_g4_check_errors(void)
{
  FDCAN_ErrorCountersTypeDef ec;
  FDCAN_ProtocolStatusTypeDef ps;
  uint8_t bus_off_now = 0u;

  if (HAL_FDCAN_GetErrorCounters(&hfdcan1, &ec) == HAL_OK)
  {
    g_can_stats.tec = (uint8_t)ec.TxErrorCnt;
    g_can_stats.rec = (uint8_t)ec.RxErrorCnt;
  }
  if ((HAL_FDCAN_GetProtocolStatus(&hfdcan1, &ps) == HAL_OK) && (ps.BusOff != 0u))
  {
    bus_off_now = 1u;
    g_can_stats.bus_off++;
    (void)HAL_FDCAN_Stop(&hfdcan1);
    can_g4_start();
  }
#if CAN_PAIR_TEST_MODE
  HAL_GPIO_WritePin(ledRed_GPIO_Port, ledRed_Pin,
                    ((bus_off_now != 0u) || (g_can_stats.tec > 0u) || (g_can_stats.rec > 0u))
                        ? GPIO_PIN_SET : GPIO_PIN_RESET);
#else
  (void)bus_off_now;
#endif
}

void CanG4_Poll(uint32_t now_ms)
{
  can_g4_receive();
#if CAN_PAIR_TEST_MODE
  if ((now_ms - s_last_tx_ms) >= CAN_G4_PAIR_ERR_PERIOD_MS)
  {
    s_last_tx_ms += CAN_G4_PAIR_ERR_PERIOD_MS;
    can_g4_check_errors();
  }
#else
  if ((now_ms - s_last_tx_ms) >= CAN_G4_HB_PERIOD_MS)
  {
    /* += 20 e non = now_ms: se il ciclo ritarda un po', il periodo resta 20 ms in media */
    s_last_tx_ms += CAN_G4_HB_PERIOD_MS;
    can_g4_send_heartbeat();
    can_g4_check_errors();
  }
#endif
}
