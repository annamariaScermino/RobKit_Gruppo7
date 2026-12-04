/**
 * @file    test_can_comm.c
 * @brief   Test di can_comm, si eseguono sul PC (non sulla scheda).
 *
 * Dalla cartella Scheda_G4:
 *   clang -std=c99 -ICore/Inc Tests/test_can_comm.c Core/Src/can_comm.c -o test_can_comm.exe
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
