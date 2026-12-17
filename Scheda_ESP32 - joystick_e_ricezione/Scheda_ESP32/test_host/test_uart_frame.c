/**
 * @file    test_uart_frame.c
 * @brief   Test della trama UART ESP32 <-> G0, si eseguono sul PC.
 *
 * Dalla cartella Scheda_ESP32:
 *   clang -std=c99 -Ilib/comm test_host/test_uart_frame.c lib/comm/uart_frame.c -o test_uart_frame.exe
 *   ./test_uart_frame.exe      -> deve stampare "ALL PASS"
 */
#include <stdio.h>
#include <string.h>
#include "uart_frame.h"

static int failures = 0;

#define CHECK(cond)                                                    \
  do {                                                                 \
    if (!(cond)) {                                                     \
      printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond);           \
      failures++;                                                      \
    }                                                                  \
  } while (0)

static void test_encode_keepalive(void)
{
  UartFrame f = {UART_ID_KEEPALIVE, 9u, 0u, {0}};
  uint8_t out[UART_FRAME_MAX];
  const uint8_t expected[5] = {0xAA, 0x00, 9, 0, 0};
  CHECK(uart_frame_encode(out, &f) == 5u);
  CHECK(memcmp(out, expected, 5) == 0);
}

static void test_encode_full_payload(void)
{
  UartFrame f = {0x30u, 1u, 8u, {1, 2, 3, 4, 5, 6, 7, 8}};
  uint8_t out[UART_FRAME_MAX];
  const uint8_t expected[13] = {0xAA, 0x30, 1, 8, 1, 2, 3, 4, 5, 6, 7, 8, 0};
  CHECK(uart_frame_encode(out, &f) == 13u);
  CHECK(memcmp(out, expected, 13) == 0);
}

static void test_encode_rejects_long_payload(void)
{
  UartFrame f = {0x30u, 1u, 9u, {0}};
  uint8_t out[UART_FRAME_MAX];
  CHECK(uart_frame_encode(out, &f) == 0u);
}

/* passa i byte al parser e restituisce quante trame complete ha trovato */
static int feed_all(UartParser *p, const uint8_t *b, uint32_t n, int *discarded)
{
  int frames = 0;
  uint32_t i;
  for (i = 0u; i < n; i++)
  {
    int r = uart_parser_feed(p, b[i]);
    if (r > 0) { frames++; }
    if (r < 0) { (*discarded)++; }
  }
  return frames;
}

static void test_roundtrip(void)
{
  UartFrame f = {0x50u, 77u, 8u, {9, 8, 7, 6, 5, 4, 3, 2}};
  uint8_t buf[UART_FRAME_MAX];
  UartParser p;
  int disc = 0;
  uint8_t n = uart_frame_encode(buf, &f);
  uart_parser_reset(&p);
  CHECK(feed_all(&p, buf, n, &disc) == 1);
  CHECK(disc == 0);
  CHECK(p.frame.id == 0x50u);
  CHECK(p.frame.seq == 77u);
  CHECK(p.frame.len == 8u);
  CHECK(memcmp(p.frame.payload, f.payload, 8) == 0);
}

static void test_garbage_before_frame(void)
{
  const uint8_t b[] = {0x13, 0x37, 0xAA, 0x00, 4, 0, 0};
  UartParser p;
  int disc = 0;
  uart_parser_reset(&p);
  CHECK(feed_all(&p, b, sizeof b, &disc) == 1);
  CHECK(disc == 2);
  CHECK(p.frame.seq == 4u);
}

static void test_bad_len_is_discarded_then_resync(void)
{
  const uint8_t b[] = {0xAA, 0x30, 1, 9, 0xAA, 0x00, 2, 0, 0};
  UartParser p;
  int disc = 0;
  uart_parser_reset(&p);
  CHECK(feed_all(&p, b, sizeof b, &disc) == 1);
  CHECK(disc == 1);
  CHECK(p.frame.seq == 2u);
}

static void test_two_frames_back_to_back(void)
{
  const uint8_t b[] = {0xAA, 0x00, 1, 0, 0, 0xAA, 0x00, 2, 0, 0};
  UartParser p;
  int disc = 0;
  uart_parser_reset(&p);
  CHECK(feed_all(&p, b, sizeof b, &disc) == 2);
  CHECK(disc == 0);
  CHECK(p.frame.seq == 2u);
}

static void test_parser_idle_only_between_frames(void)
{
  UartParser p;
  uart_parser_reset(&p);
  CHECK(uart_parser_idle(&p) == 1);
  (void)uart_parser_feed(&p, 0xAA);
  (void)uart_parser_feed(&p, 0x30);
  CHECK(uart_parser_idle(&p) == 0);
  (void)uart_parser_feed(&p, 1);
  (void)uart_parser_feed(&p, 0);
  (void)uart_parser_feed(&p, 0);
  CHECK(uart_parser_idle(&p) == 1);
}

int main(void)
{
  test_encode_keepalive();
  test_encode_full_payload();
  test_encode_rejects_long_payload();
  test_roundtrip();
  test_garbage_before_frame();
  test_bad_len_is_discarded_then_resync();
  test_two_frames_back_to_back();
  test_parser_idle_only_between_frames();
  if (failures == 0) {
    printf("ALL PASS\n");
    return 0;
  }
  printf("%d FAILED\n", failures);
  return 1;
}
