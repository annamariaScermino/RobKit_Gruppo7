/**
 * @file    test_can_g40.c
 * @brief   Test di can_g40.c (G40 motori) sul PC, con una HAL FDCAN finta.
 *
 * Sta qui e non in Scheda_G40 perché il progetto CubeIDE della G40
 * compila tutte le cartelle e troverebbe un secondo main().
 *
 * Dalla cartella Scheda_G4:
 *   gcc -std=c99 -Wall -Wextra -ITests/stub_g40 -I../Scheda_G40/Core/Inc
 *       Tests/test_can_g40.c ../Scheda_G40/Core/Src/can_g40.c
 *       ../Scheda_G40/Core/Src/can_comm.c -o test_can_g40.exe
 *   ./test_can_g40.exe      -> deve stampare "ALL PASS"
 */
#include <stdio.h>
#include <string.h>
#include "fdcan.h"
#include "can_g40.h"

static int failures = 0;

#define CHECK(cond)                                                    \
  do {                                                                 \
    if (!(cond)) {                                                     \
      printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond);           \
      failures++;                                                      \
    }                                                                  \
  } while (0)

/* ---------------- HAL finta ---------------- */

FDCAN_HandleTypeDef hfdcan2;

#define RXQ  8u
static FDCAN_RxHeaderTypeDef rx_hdr[RXQ];
static uint8_t  rx_data[RXQ][8];
static uint32_t rx_n, rx_i;

static uint32_t tx_n;              /* frame inviati */
static uint32_t tx_id;
static uint8_t  tx_data[8];        /* ultimo frame inviato */

static FDCAN_FilterTypeDef filt;
static uint32_t filt_set, glob_non_std, starts, errors;

void Error_Handler(void) { errors++; }
uint32_t HAL_GetTick(void) { return 0u; }

HAL_StatusTypeDef HAL_FDCAN_ConfigFilter(FDCAN_HandleTypeDef *h, FDCAN_FilterTypeDef *f)
{
  (void)h; filt = *f; filt_set++; return HAL_OK;
}
HAL_StatusTypeDef HAL_FDCAN_ConfigGlobalFilter(FDCAN_HandleTypeDef *h, uint32_t non_std,
                                               uint32_t non_ext, uint32_t rej_std, uint32_t rej_ext)
{
  (void)h; (void)non_ext; (void)rej_std; (void)rej_ext; glob_non_std = non_std; return HAL_OK;
}
HAL_StatusTypeDef HAL_FDCAN_Start(FDCAN_HandleTypeDef *h) { (void)h; starts++; return HAL_OK; }
HAL_StatusTypeDef HAL_FDCAN_Stop(FDCAN_HandleTypeDef *h)  { (void)h; return HAL_OK; }
uint32_t HAL_FDCAN_GetRxFifoFillLevel(FDCAN_HandleTypeDef *h, uint32_t fifo)
{
  (void)h; (void)fifo; return rx_n - rx_i;
}
HAL_StatusTypeDef HAL_FDCAN_GetRxMessage(FDCAN_HandleTypeDef *h, uint32_t fifo,
                                         FDCAN_RxHeaderTypeDef *hdr, uint8_t *data)
{
  (void)h; (void)fifo;
  if (rx_i >= rx_n) { return HAL_ERROR; }
  *hdr = rx_hdr[rx_i];
  memcpy(data, rx_data[rx_i], 8);
  rx_i++;
  return HAL_OK;
}
uint32_t HAL_FDCAN_GetTxFifoFreeLevel(FDCAN_HandleTypeDef *h) { (void)h; return 3u; }
HAL_StatusTypeDef HAL_FDCAN_AddMessageToTxFifoQ(FDCAN_HandleTypeDef *h,
                                                const FDCAN_TxHeaderTypeDef *hdr, const uint8_t *data)
{
  (void)h; tx_id = hdr->Identifier; memcpy(tx_data, data, 8); tx_n++; return HAL_OK;
}
HAL_StatusTypeDef HAL_FDCAN_GetErrorCounters(FDCAN_HandleTypeDef *h, FDCAN_ErrorCountersTypeDef *ec)
{
  (void)h; ec->TxErrorCnt = 0u; ec->RxErrorCnt = 0u; return HAL_OK;
}
HAL_StatusTypeDef HAL_FDCAN_GetProtocolStatus(FDCAN_HandleTypeDef *h, FDCAN_ProtocolStatusTypeDef *ps)
{
  (void)h; ps->BusOff = 0u; return HAL_OK;
}

/* ---------------- aiuti ---------------- */

static void push(uint32_t id, const uint8_t data[8])
{
  if (rx_i == rx_n)
  {
    rx_i = rx_n = 0u;   /* coda letta tutta: si riparte dall'inizio */
  }
  rx_hdr[rx_n].Identifier = id;
  rx_hdr[rx_n].IdType = FDCAN_STANDARD_ID;
  rx_hdr[rx_n].DataLength = FDCAN_DLC_BYTES_8;
  memcpy(rx_data[rx_n], data, 8);
  rx_n++;
}

static void push_cmd(int16_t v_sx, int16_t v_dx, uint8_t flag, uint8_t seq)
{
  uint8_t d[8];
  CanMotorCmd c = {v_sx, v_dx, flag, 0x01u};
  can_comm_pack_motor_cmd(d, &c, seq);
  push(CAN_ID_MOTOR_CMD, d);
}

static void push_stop(uint8_t seq)
{
  uint8_t d[8];
  can_comm_pack_stop(d, 0u, 0x01u, seq);
  push(CAN_ID_STOP, d);
}

static void last_status(CanMotorStatus *s)
{
  CHECK(tx_id == CAN_ID_MOTOR_STATUS);
  can_comm_unpack_motor_status(tx_data, s);
}

/* Tutti i test partono da t = 1000 ms: la G40 è appena accesa. */
#define T0  1000u

/* ---------------- test ---------------- */

/* Gira per primo: lo stato di can_g40.c è quello dell'accensione. */
static void test_boot_and_filter(void)
{
  CanMotorStatus s;

  hfdcan2.Init.StdFiltersNbr = 1u;
  CanG40_Init();
  CHECK(filt_set == 1u);
  CHECK(filt.FilterType == FDCAN_FILTER_DUAL);
  CHECK(filt.FilterID1 == CAN_ID_STOP);
  CHECK(filt.FilterID2 == CAN_ID_MOTOR_CMD);
  CHECK(glob_non_std == FDCAN_REJECT);
  CHECK(starts == 1u);

  /* nessun comando: fermo e TIMEOUT, lo stato parte comunque ogni 20 ms */
  CanG40_Poll(T0, 0.0f, 0.0f);
  CHECK(CanG40_RefSx() == 0.0f);
  CHECK(CanG40_RefDx() == 0.0f);
  CHECK(tx_n == 1u);
  last_status(&s);
  CHECK(s.flag == CAN_MST_FLAG_TIMEOUT);
  CanG40_Poll(T0 + 10u, 0.0f, 0.0f);
  CHECK(tx_n == 1u);
  CanG40_Poll(T0 + 20u, 0.0f, 0.0f);
  CHECK(tx_n == 2u);
}

static void test_cmd_sets_refs_and_reply(void)
{
  CanMotorStatus s;
  uint32_t before = tx_n;

  push_cmd(750, -300, CAN_CMD_FLAG_ENABLE, 17u);
  CanG40_Poll(T0 + 30u, 499.6f, -0.4f);
  CHECK(CanG40_RefSx() == 750.0f);
  CHECK(CanG40_RefDx() == -300.0f);
  CHECK(tx_n == before + 1u);          /* risposta subito dopo il comando */
  last_status(&s);
  CHECK(s.echo == 17u);
  CHECK(s.flag == CAN_MST_FLAG_ENABLE);
  CHECK(s.vel_sx == 500);              /* arrotondato */
  CHECK(s.vel_dx == 0);
  CHECK(g_can_g40_stats.motor_cmd.rx_ok == 1u);
}

static void test_enable_off_gives_zero(void)
{
  push_cmd(750, 750, 0u, 18u);
  CanG40_Poll(T0 + 40u, 0.0f, 0.0f);
  CHECK(CanG40_RefSx() == 0.0f);
  CHECK(CanG40_RefDx() == 0.0f);
  CHECK(g_can_g40_stats.flag == 0u);
}

static void test_timeout(void)
{
  CanMotorStatus s;

  push_cmd(400, 400, CAN_CMD_FLAG_ENABLE, 19u);
  CanG40_Poll(T0 + 50u, 0.0f, 0.0f);
  CHECK(CanG40_RefSx() == 400.0f);

  /* 190 ms senza comandi: ancora buono */
  CanG40_Poll(T0 + 240u, 0.0f, 0.0f);
  CHECK(CanG40_RefSx() == 400.0f);
  CHECK(g_can_g40_stats.timeouts == 0u);

  /* 200 ms: scaduto */
  CanG40_Poll(T0 + 250u, 0.0f, 0.0f);
  CHECK(CanG40_RefSx() == 0.0f);
  CHECK(CanG40_RefDx() == 0.0f);
  CHECK(g_can_g40_stats.timeouts == 1u);
  CanG40_Poll(T0 + 270u, 0.0f, 0.0f);
  last_status(&s);
  CHECK(s.flag == CAN_MST_FLAG_TIMEOUT);
  CHECK(g_can_g40_stats.timeouts == 1u);   /* contato una volta sola */

  /* i comandi ripartono */
  push_cmd(400, 400, CAN_CMD_FLAG_ENABLE, 20u);
  CanG40_Poll(T0 + 280u, 0.0f, 0.0f);
  CHECK(CanG40_RefSx() == 400.0f);
  CHECK((g_can_g40_stats.flag & CAN_MST_FLAG_TIMEOUT) == 0u);
}

static void test_stop_latch_and_rearm(void)
{
  CanMotorStatus s;

  push_stop(0u);
  CanG40_Poll(T0 + 290u, 0.0f, 0.0f);
  CHECK(CanG40_RefSx() == 0.0f);
  CHECK(g_can_g40_stats.flag == CAN_MST_FLAG_STOP);
  CHECK(g_can_g40_stats.stop.rx_ok == 1u);

  /* ENABLE a 1 subito dopo lo stop: ignorato */
  push_cmd(400, 400, CAN_CMD_FLAG_ENABLE, 21u);
  CanG40_Poll(T0 + 300u, 0.0f, 0.0f);
  CHECK(CanG40_RefSx() == 0.0f);
  last_status(&s);
  CHECK(s.flag == CAN_MST_FLAG_STOP);
  CHECK(s.echo == 21u);

  /* ENABLE a 0 senza REARM: lo stop resta */
  push_cmd(0, 0, 0u, 22u);
  CanG40_Poll(T0 + 305u, 0.0f, 0.0f);
  CHECK(g_can_g40_stats.flag == CAN_MST_FLAG_STOP);

  /* REARM insieme a ENABLE 1: non vale, lo stop resta */
  push_cmd(100, 100, (uint8_t)(CAN_CMD_FLAG_ENABLE | CAN_CMD_FLAG_REARM), 23u);
  CanG40_Poll(T0 + 308u, 0.0f, 0.0f);
  CHECK(CanG40_RefSx() == 0.0f);
  CHECK(g_can_g40_stats.flag == CAN_MST_FLAG_STOP);

  /* riarmo esplicito (REARM, ENABLE a 0), poi si riparte */
  push_cmd(0, 0, CAN_CMD_FLAG_REARM, 24u);
  CanG40_Poll(T0 + 310u, 0.0f, 0.0f);
  CHECK(g_can_g40_stats.flag == 0u);
  push_cmd(-200, 300, CAN_CMD_FLAG_ENABLE, 25u);
  CanG40_Poll(T0 + 320u, 0.0f, 0.0f);
  CHECK(CanG40_RefSx() == -200.0f);
  CHECK(CanG40_RefDx() == 300.0f);
  CHECK(g_can_g40_stats.flag == CAN_MST_FLAG_ENABLE);
}

static void test_stop_and_cmd_same_poll(void)
{
  /* stop e comando nello stesso giro: vale l'ordine di arrivo, resta fermo */
  push_stop(1u);
  push_cmd(500, 500, CAN_CMD_FLAG_ENABLE, 26u);
  CanG40_Poll(T0 + 330u, 0.0f, 0.0f);
  CHECK(CanG40_RefSx() == 0.0f);
  CHECK((g_can_g40_stats.flag & CAN_MST_FLAG_STOP) != 0u);
}

static void test_wrong_frames_ignored(void)
{
  uint8_t d[8] = {0};
  uint32_t other = g_can_g40_stats.rx_other;

  push(CAN_ID_HB_H7, d);
  rx_hdr[rx_n - 1u].DataLength = 4u;
  push(CAN_ID_MOTOR_CMD, d);
  rx_hdr[rx_n - 1u].DataLength = 4u;
  CanG40_Poll(T0 + 340u, 0.0f, 0.0f);
  CHECK(g_can_g40_stats.rx_other == other + 2u);
  CHECK(g_can_g40_stats.motor_cmd.rx_ok == 10u);  /* quello corto non conta */
}

/* 0x030 corrotto: scartato e contato, i riferimenti non cambiano */
static void test_bad_crc_cmd_dropped(void)
{
  uint8_t d[8];
  CanMotorCmd c = {900, 900, CAN_CMD_FLAG_ENABLE, 0x01u};
  uint32_t ok = g_can_g40_stats.motor_cmd.rx_ok;
  uint32_t err = g_can_g40_stats.crc_err;
  float sx = CanG40_RefSx();

  can_comm_pack_motor_cmd(d, &c, 200u);
  d[0] ^= 0x04u;                       /* un bit sbagliato */
  push(CAN_ID_MOTOR_CMD, d);
  CanG40_Poll(T0 + 345u, 0.0f, 0.0f);
  CHECK(g_can_g40_stats.crc_err == err + 1u);
  CHECK(g_can_g40_stats.motor_cmd.rx_ok == ok);
  CHECK(CanG40_RefSx() == sx);
}

/* 0x010 corrotto: lo stop si applica lo stesso (fermarsi è sicuro) */
static void test_bad_crc_stop_still_stops(void)
{
  uint8_t d[8];
  uint32_t err = g_can_g40_stats.crc_err;

  push_cmd(500, 500, CAN_CMD_FLAG_ENABLE, 201u);
  CanG40_Poll(T0 + 350u, 0.0f, 0.0f);
  can_comm_pack_stop(d, 0u, 0x01u, 99u);
  d[7] ^= 0xFFu;
  push(CAN_ID_STOP, d);
  CanG40_Poll(T0 + 360u, 0.0f, 0.0f);
  CHECK(g_can_g40_stats.crc_err == err + 1u);
  CHECK(CanG40_RefSx() == 0.0f);
  CHECK(CanG40_RefDx() == 0.0f);
  CHECK(CanG40_MotorsEnabled() == 0u);
  /* ENABLE 1 non basta: serve prima il riarmo */
  push_cmd(500, 500, CAN_CMD_FLAG_ENABLE, 202u);
  CanG40_Poll(T0 + 370u, 0.0f, 0.0f);
  CHECK(CanG40_MotorsEnabled() == 0u);
  push_cmd(0, 0, CAN_CMD_FLAG_REARM, 203u);
  CanG40_Poll(T0 + 380u, 0.0f, 0.0f);
  push_cmd(500, 500, CAN_CMD_FLAG_ENABLE, 204u);
  CanG40_Poll(T0 + 390u, 0.0f, 0.0f);
  CHECK(CanG40_MotorsEnabled() == 1u);
}

static void test_no_filter_accepts_all(void)
{
  hfdcan2.Init.StdFiltersNbr = 0u;
  filt_set = 0u;
  CanG40_Init();
  CHECK(filt_set == 0u);
  CHECK(glob_non_std == FDCAN_ACCEPT_IN_RX_FIFO0);
}

int main(void)
{
  test_boot_and_filter();
  test_cmd_sets_refs_and_reply();
  test_enable_off_gives_zero();
  test_timeout();
  test_stop_latch_and_rearm();
  test_stop_and_cmd_same_poll();
  test_wrong_frames_ignored();
  test_bad_crc_cmd_dropped();
  test_bad_crc_stop_still_stops();
  test_no_filter_accepts_all();
  CHECK(errors == 0u);
  if (failures == 0) {
    printf("ALL PASS\n");
    return 0;
  }
  printf("%d FAILED\n", failures);
  return 1;
}
