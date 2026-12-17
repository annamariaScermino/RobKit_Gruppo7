/**
 * @file    test_can_comm.c
 * @brief   Test di can_comm, si eseguono sul PC (non sulla scheda).
 *
 * Dalla cartella Scheda_G4:
 *   gcc -std=c99 -Wall -Wextra -ICore/Inc Tests/test_can_comm.c Core/Src/can_comm.c -o test_can_comm.exe
 *   ./test_can_comm.exe      -> deve stampare "ALL PASS"
 */
#include <stdio.h>
#include <string.h>
#include "can_comm.h"

static int failures = 0;

#define CHECK(cond)                                                    \
  do {                                                                 \
    if (!(cond)) {                                                     \
      printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond);           \
      failures++;                                                      \
    }                                                                  \
  } while (0)

static void test_pack_hb(void)
{
  uint8_t out[8];
  const uint8_t expected[8] = {0, 0, 0, 0, 0, 7, 200, 0};
  memset(out, 0xFF, sizeof out);
  can_comm_pack_hb(out, 7u, 200u, 0x00u);
  CHECK(memcmp(out, expected, 8) == 0);
  CHECK(can_comm_seq(out) == 200u);
}

static void test_ids_priority(void)
{
  /* ID più basso vince l'arbitraggio: lo stop deve passare per primo */
  CHECK(CAN_ID_STOP < CAN_ID_HB_H7);
  CHECK(CAN_ID_HB_G4 < CAN_ID_MOTOR_CMD);
  CHECK(CAN_ID_MOTOR_CMD < CAN_ID_REMOTE_CMD);
  CHECK(CAN_ID_REMOTE_CMD < CAN_ID_MOTOR_STATUS);
}

static void test_pack_motor_cmd(void)
{
  uint8_t out[8];
  CanMotorCmd c = {1506, -300, CAN_CMD_FLAG_ENABLE, 0x01u};
  CanMotorCmd r;
  /* 1506 = 0x05E2, -300 = 0xFED4 */
  const uint8_t expected[8] = {0xE2, 0x05, 0xD4, 0xFE, 0x01, 0x01, 9, 0};
  memset(out, 0xFF, sizeof out);
  can_comm_pack_motor_cmd(out, &c, 9u);
  CHECK(memcmp(out, expected, 7) == 0);
  CHECK(out[7] == can_comm_crc8(CAN_ID_MOTOR_CMD, out));
  CHECK(can_comm_crc_ok(CAN_ID_MOTOR_CMD, out) == 1u);
  CHECK(can_comm_seq(out) == 9u);
  can_comm_unpack_motor_cmd(out, &r);
  CHECK(r.v_sx == 1506);
  CHECK(r.v_dx == -300);
  CHECK(r.flag == CAN_CMD_FLAG_ENABLE);
  CHECK(r.master_id == 0x01u);
}

static void test_motor_cmd_limits(void)
{
  uint8_t out[8];
  CanMotorCmd c = {INT16_MIN, INT16_MAX, 0u, 0u};
  CanMotorCmd r;
  can_comm_pack_motor_cmd(out, &c, 0u);
  can_comm_unpack_motor_cmd(out, &r);
  CHECK(r.v_sx == INT16_MIN);
  CHECK(r.v_dx == INT16_MAX);
}

static void test_pack_remote(void)
{
  uint8_t out[8];
  CanRemoteCmd c = {-100, 100, 0, -1,
                    (uint8_t)(CAN_REM_FLAG_LINK_OK | CAN_REM_FLAG_J2_SW | (0x05u << CAN_REM_FLAG_BTN_SHIFT)),
                    0x02u, 3u, 0u};
  CanRemoteCmd r;
  const uint8_t expected[8] = {0x9C, 0x64, 0x00, 0xFF, 0x2D, 0x02, 77, 3};
  can_comm_pack_remote(out, &c, 77u);
  CHECK(memcmp(out, expected, 8) == 0);
  CHECK(can_comm_seq(out) == 77u);
  can_comm_unpack_remote(out, &r);
  CHECK(r.j1_x == -100);
  CHECK(r.j1_y == 100);
  CHECK(r.j2_y == -1);
  CHECK((r.flag & CAN_REM_FLAG_LINK_OK) != 0u);
  CHECK((r.flag & 0x80u) == 0u);   /* bit7 libero per la parità */
  CHECK(r.btn_events == 0x02u);
  CHECK(r.age_10ms == 3u);
  CHECK(r.mode == 0u);
}

/* B5: bit0..2 pressioni, bit3..6 stato del radiocomando (modo), bit7 libero */
static void test_pack_remote_mode(void)
{
  uint8_t out[8];
  CanRemoteCmd c = {0, 0, 0, 0, CAN_REM_FLAG_LINK_OK, 0x04u, 0u,
                    (uint8_t)(CAN_REM_MODE_ESTOP | CAN_REM_MODE_AUTOPILOT)};
  CanRemoteCmd r;
  can_comm_pack_remote(out, &c, 0u);
  CHECK(out[5] == (uint8_t)(0x04u | (0x02u << 3) | (0x08u << 3)));
  CHECK((out[5] & 0x80u) == 0u);
  can_comm_unpack_remote(out, &r);
  CHECK(r.btn_events == 0x04u);
  CHECK(r.mode == (uint8_t)(CAN_REM_MODE_ESTOP | CAN_REM_MODE_AUTOPILOT));

  /* valori fuori campo non sconfinano negli altri bit */
  c.btn_events = 0xFFu;
  c.mode = 0xFFu;
  can_comm_pack_remote(out, &c, 0u);
  CHECK(out[5] == 0x7Fu);
  can_comm_unpack_remote(out, &r);
  CHECK(r.btn_events == 0x07u);
  CHECK(r.mode == 0x0Fu);
}

static void test_pack_motor_status(void)
{
  uint8_t out[8];
  CanMotorStatus s = {-1, 256, (uint8_t)(CAN_MST_FLAG_STOP | CAN_MST_FLAG_TIMEOUT), 41u};
  CanMotorStatus r;
  const uint8_t expected[8] = {0xFF, 0xFF, 0x00, 0x01, 0x06, 41, 200, 0};
  memset(out, 0xFF, sizeof out);
  can_comm_pack_motor_status(out, &s, 200u);
  CHECK(memcmp(out, expected, 7) == 0);
  CHECK(can_comm_crc_ok(CAN_ID_MOTOR_STATUS, out) == 1u);
  can_comm_unpack_motor_status(out, &r);
  CHECK(r.vel_sx == -1);
  CHECK(r.vel_dx == 256);
  CHECK(r.flag == (CAN_MST_FLAG_STOP | CAN_MST_FLAG_TIMEOUT));
  CHECK(r.echo == 41u);
}

/* Valore di controllo dello standard CRC-8/AUTOSAR */
static void test_crc8_check_value(void)
{
  const uint8_t s[9] = {'1', '2', '3', '4', '5', '6', '7', '8', '9'};
  CHECK(can_comm_crc8_buf(s, 9u) == 0xDFu);
  CHECK(can_comm_crc8_buf(s, 0u) == 0x00u);   /* 0xFF ^ 0xFF */
}

static void test_pack_stop(void)
{
  uint8_t out[8];
  const uint8_t expected[7] = {3u, 0, 0, 0, 0, 0x01u, 12u};
  memset(out, 0xFF, sizeof out);
  can_comm_pack_stop(out, 3u, 0x01u, 12u);
  CHECK(memcmp(out, expected, 7) == 0);
  CHECK(can_comm_crc_ok(CAN_ID_STOP, out) == 1u);
}

/* Ogni bit sbagliato in B0..B7 deve essere visto */
static void test_crc_detects_single_bit(void)
{
  uint8_t out[8];
  CanMotorCmd c = {750, 750, CAN_CMD_FLAG_ENABLE, 0x01u};
  uint32_t byte, bit, missed = 0u;
  can_comm_pack_motor_cmd(out, &c, 33u);
  for (byte = 0u; byte < 8u; byte++)
  {
    for (bit = 0u; bit < 8u; bit++)
    {
      out[byte] ^= (uint8_t)(1u << bit);
      if (can_comm_crc_ok(CAN_ID_MOTOR_CMD, out) != 0u) { missed++; }
      out[byte] ^= (uint8_t)(1u << bit);
    }
  }
  CHECK(missed == 0u);
  CHECK(can_comm_crc_ok(CAN_ID_MOTOR_CMD, out) == 1u);
}

/* Tutti gli errori su 2 e 3 bit dei 64 bit del frame devono essere visti */
static void flip(uint8_t *d, uint32_t b) { d[b / 8u] ^= (uint8_t)(1u << (b % 8u)); }

static void test_crc_detects_two_and_three_bits(void)
{
  uint8_t out[8];
  CanMotorStatus s = {-1200, 845, CAN_MST_FLAG_ENABLE, 77u};
  uint32_t a, b, c, missed = 0u, tried = 0u;
  can_comm_pack_motor_status(out, &s, 5u);
  for (a = 0u; a < 64u; a++)
  {
    for (b = a + 1u; b < 64u; b++)
    {
      flip(out, a); flip(out, b);
      tried++;
      if (can_comm_crc_ok(CAN_ID_MOTOR_STATUS, out) != 0u) { missed++; }
      for (c = b + 1u; c < 64u; c++)
      {
        flip(out, c);
        tried++;
        if (can_comm_crc_ok(CAN_ID_MOTOR_STATUS, out) != 0u) { missed++; }
        flip(out, c);
      }
      flip(out, a); flip(out, b);
    }
  }
  CHECK(tried == 2016u + 41664u);
  CHECK(missed == 0u);
  CHECK(can_comm_crc_ok(CAN_ID_MOTOR_STATUS, out) == 1u);
}

/* Stesso payload sotto un altro ID: scartato */
static void test_crc_detects_wrong_id(void)
{
  uint8_t out[8];
  CanMotorStatus s = {100, 100, 0u, 0u};
  can_comm_pack_motor_status(out, &s, 1u);
  CHECK(can_comm_crc_ok(CAN_ID_MOTOR_STATUS, out) == 1u);
  CHECK(can_comm_crc_ok(CAN_ID_MOTOR_CMD, out) == 0u);
  CHECK(can_comm_crc_ok(CAN_ID_STOP, out) == 0u);
}

static void test_first_frame_counts_no_loss(void)
{
  CanSeqTrack t = {0};
  can_seq_update(&t, 42u);
  CHECK(t.rx_ok == 1u);
  CHECK(t.rx_lost == 0u);
  CHECK(t.rx_dup == 0u);
}

static void test_consecutive_no_loss(void)
{
  CanSeqTrack t = {0};
  can_seq_update(&t, 10u);
  can_seq_update(&t, 11u);
  CHECK(t.rx_ok == 2u);
  CHECK(t.rx_lost == 0u);
}

static void test_gap_counts_lost(void)
{
  CanSeqTrack t = {0};
  can_seq_update(&t, 10u);
  can_seq_update(&t, 13u);
  CHECK(t.rx_ok == 2u);
  CHECK(t.rx_lost == 2u);
}

static void test_wrap_255_to_0_no_loss(void)
{
  CanSeqTrack t = {0};
  can_seq_update(&t, 255u);
  can_seq_update(&t, 0u);
  CHECK(t.rx_ok == 2u);
  CHECK(t.rx_lost == 0u);
}

static void test_gap_across_wrap(void)
{
  CanSeqTrack t = {0};
  can_seq_update(&t, 250u);
  can_seq_update(&t, 2u);
  CHECK(t.rx_ok == 2u);
  CHECK(t.rx_lost == 7u);
}

static void test_repeated_seq_is_duplicate(void)
{
  CanSeqTrack t = {0};
  can_seq_update(&t, 5u);
  can_seq_update(&t, 5u);
  CHECK(t.rx_ok == 1u);
  CHECK(t.rx_dup == 1u);
  CHECK(t.rx_lost == 0u);
}

int main(void)
{
  test_pack_hb();
  test_ids_priority();
  test_pack_motor_cmd();
  test_motor_cmd_limits();
  test_pack_remote();
  test_pack_remote_mode();
  test_pack_motor_status();
  test_crc8_check_value();
  test_pack_stop();
  test_crc_detects_single_bit();
  test_crc_detects_two_and_three_bits();
  test_crc_detects_wrong_id();
  test_first_frame_counts_no_loss();
  test_consecutive_no_loss();
  test_gap_counts_lost();
  test_wrap_255_to_0_no_loss();
  test_gap_across_wrap();
  test_repeated_seq_is_duplicate();
  if (failures == 0) {
    printf("ALL PASS\n");
    return 0;
  }
  printf("%d FAILED\n", failures);
  return 1;
}
