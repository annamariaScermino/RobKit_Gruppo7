/**
 * @file    test_esp32_remote_rx.c
 * @brief   Test di remote_rx (ESP32 del rover: pacchetti ESP-NOW -> 0x040),
 *          si eseguono sul PC.
 *
 * Dalla cartella del repo: sh Scheda_G4/Tests/run_tests.sh
 */
#include <stdio.h>
#include <string.h>
#include "can_comm.h"
#include "remote_rx.h"

static int failures = 0;

#define CHECK(cond)                                                    \
  do {                                                                 \
    if (!(cond)) {                                                     \
      printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond);           \
      failures++;                                                      \
    }                                                                  \
  } while (0)

static ControllerPacket pkt(int16_t j1x, int16_t j1y, int16_t j2x, int16_t j2y,
                            uint8_t btn_state, uint8_t btn_events, uint8_t mode_flags)
{
  ControllerPacket p;
  memset(&p, 0, sizeof p);
  p.magic = PACKET_MAGIC;
  p.j1_x = j1x;
  p.j1_y = j1y;
  p.j2_x = j2x;
  p.j2_y = j2y;
  p.btn_state = btn_state;
  p.btn_events = btn_events;
  p.mode_flags = mode_flags;
  return p;
}

static SupervisorCmdPacket cmd(uint8_t id, uint8_t arg)
{
  SupervisorCmdPacket c;
  memset(&c, 0, sizeof c);
  c.magic = CMD_PACKET_MAGIC;
  c.target = SUP_TARGET_ALL;
  c.cmd = id;
  c.arg = arg;
  return c;
}

static int feed_pkt(RemoteRx *s, ControllerPacket p, uint32_t now)
{
  return remote_rx_feed(s, (const uint8_t *)&p, (int)sizeof p, now);
}

static int feed_cmd(RemoteRx *s, SupervisorCmdPacket c, uint32_t now)
{
  return remote_rx_feed(s, (const uint8_t *)&c, (int)sizeof c, now);
}

/* I bit del modo del radiocomando e dello 0x040 devono coincidere */
static void test_mode_bits_match_controller(void)
{
  CHECK(MODE_FLAG_REV_ROT180 == CAN_REM_MODE_REV_ROT180);
  CHECK(MODE_FLAG_ESTOP      == CAN_REM_MODE_ESTOP);
  CHECK(MODE_FLAG_PIVOT_180  == CAN_REM_MODE_PIVOT_180);
  CHECK(MODE_FLAG_AUTOPILOT  == CAN_REM_MODE_AUTOPILOT);
}

/* Prima di qualunque pacchetto: LINK_OK a 0, tutto a 0, età 255 */
static void test_no_packet_yet(void)
{
  RemoteRx s;
  CanRemoteCmd r;
  remote_rx_init(&s);
  remote_rx_to_can(&s, 1000u, &r);
  CHECK(r.flag == 0u);
  CHECK(r.j1_x == 0 && r.j2_x == 0);
  CHECK(r.mode == 0u);
  CHECK(r.age_10ms == 255u);
}

/* Assi da ±JOY_SCALE_MAX (500) a ±100 %, pulsanti e modo nello 0x040 */
static void test_periodic_to_can(void)
{
  RemoteRx s;
  CanRemoteCmd r;
  remote_rx_init(&s);
  CHECK(feed_pkt(&s, pkt(500, -500, 250, -5, 0x03u, 0x04u,
                         (uint8_t)(MODE_FLAG_AUTOPILOT | MODE_FLAG_REV_ROT180)), 100u) == 0);
  remote_rx_to_can(&s, 130u, &r);
  CHECK(r.j1_x == 100);
  CHECK(r.j1_y == -100);
  CHECK(r.j2_x == 50);
  CHECK(r.j2_y == -1);
  CHECK((r.flag & CAN_REM_FLAG_LINK_OK) != 0u);
  CHECK(((r.flag >> CAN_REM_FLAG_BTN_SHIFT) & 0x07u) == 0x03u);
  CHECK(r.btn_events == 0x04u);
  CHECK(r.mode == (uint8_t)(CAN_REM_MODE_AUTOPILOT | CAN_REM_MODE_REV_ROT180));
  CHECK(r.age_10ms == 3u);
}

/* Valori fuori scala: si taglia a ±100 */
static void test_axis_clamp(void)
{
  RemoteRx s;
  CanRemoteCmd r;
  remote_rx_init(&s);
  (void)feed_pkt(&s, pkt(32767, -32768, 0, 0, 0u, 0u, 0u), 0u);
  remote_rx_to_can(&s, 0u, &r);
  CHECK(r.j1_x == 100);
  CHECK(r.j1_y == -100);
}

/* Pressioni accumulate tra due 0x040, poi azzerate */
static void test_events_accumulate_once(void)
{
  RemoteRx s;
  CanRemoteCmd r;
  remote_rx_init(&s);
  (void)feed_pkt(&s, pkt(0, 0, 0, 0, 0u, 0x01u, 0u), 0u);
  (void)feed_pkt(&s, pkt(0, 0, 0, 0, 0u, 0x02u, 0u), 5u);
  remote_rx_to_can(&s, 10u, &r);
  CHECK(r.btn_events == 0x03u);
  remote_rx_to_can(&s, 30u, &r);
  CHECK(r.btn_events == 0u);
}

/* Oltre REMOTE_RX_TIMEOUT_MS: LINK_OK a 0, assi, pulsanti e modo a 0 */
static void test_timeout_clears(void)
{
  RemoteRx s;
  CanRemoteCmd r;
  remote_rx_init(&s);
  (void)feed_pkt(&s, pkt(500, 0, 500, 0, 0x07u, 0u, MODE_FLAG_AUTOPILOT), 0u);
  remote_rx_to_can(&s, REMOTE_RX_TIMEOUT_MS, &r);
  CHECK(r.flag == 0u);
  CHECK(r.j1_x == 0 && r.j2_x == 0);
  CHECK(r.mode == 0u);
  CHECK(r.age_10ms == (uint8_t)(REMOTE_RX_TIMEOUT_MS / 10u));
}

/* Pacchetto arrivato "dopo" now (millis letto prima): età 0, non enorme */
static void test_packet_newer_than_now(void)
{
  RemoteRx s;
  CanRemoteCmd r;
  remote_rx_init(&s);
  (void)feed_pkt(&s, pkt(0, 0, 0, 0, 0u, 0u, 0u), 1001u);
  remote_rx_to_can(&s, 1000u, &r);
  CHECK((r.flag & CAN_REM_FLAG_LINK_OK) != 0u);
  CHECK(r.age_10ms == 0u);
}

/* Lunghezza o magic sbagliati: scartati e contati */
static void test_bad_packets(void)
{
  RemoteRx s;
  ControllerPacket p = pkt(0, 0, 0, 0, 0u, 0u, 0u);
  SupervisorCmdPacket c = cmd(0x77u, 0u);   /* comando sconosciuto */
  remote_rx_init(&s);
  CHECK(remote_rx_feed(&s, (const uint8_t *)&p, (int)sizeof p - 1, 0u) < 0);
  p.magic = 0x00u;
  CHECK(feed_pkt(&s, p, 0u) < 0);
  CHECK(feed_cmd(&s, c, 0u) < 0);
  CHECK(remote_rx_feed(&s, (const uint8_t *)&p, 0, 0u) < 0);
  CHECK(s.bad == 4u);
}

/* E-STOP da comando: flag nel modo subito (feed ritorna 1 = 0x040 da mandare ora) */
static void test_estop_cmd(void)
{
  RemoteRx s;
  CanRemoteCmd r;
  remote_rx_init(&s);
  (void)feed_pkt(&s, pkt(0, 0, 300, 0, 0u, 0u, MODE_FLAG_AUTOPILOT), 0u);
  CHECK(feed_cmd(&s, cmd(SUP_CMD_EMERGENCY_STOP, 1u), 5u) == 1);
  remote_rx_to_can(&s, 6u, &r);
  CHECK((r.mode & CAN_REM_MODE_ESTOP) != 0u);
  CHECK((r.mode & CAN_REM_MODE_AUTOPILOT) == 0u);   /* il radiocomando torna in MANUALE */
  CHECK(r.j2_x == 0 && r.j1_x == 0);                /* in E-STOP assi a 0 */
}

/* E-STOP arrivato quando i periodici erano già persi: deve passare lo stesso */
static void test_estop_cmd_with_stale_link(void)
{
  RemoteRx s;
  CanRemoteCmd r;
  remote_rx_init(&s);
  (void)feed_pkt(&s, pkt(200, 200, 300, 0, 0u, 0u, 0u), 0u);
  (void)feed_cmd(&s, cmd(SUP_CMD_EMERGENCY_STOP, 1u), 500u);
  remote_rx_to_can(&s, 501u, &r);
  CHECK((r.flag & CAN_REM_FLAG_LINK_OK) != 0u);
  CHECK((r.mode & CAN_REM_MODE_ESTOP) != 0u);
  CHECK(r.j1_x == 0 && r.j1_y == 0 && r.j2_x == 0 && r.j2_y == 0);
}

/* Invio CAN fallito: le pressioni tornano indietro e partono col frame dopo */
static void test_events_restored_after_tx_fail(void)
{
  RemoteRx s;
  CanRemoteCmd r;
  remote_rx_init(&s);
  (void)feed_pkt(&s, pkt(0, 0, 0, 0, 0u, 0x01u, 0u), 0u);
  remote_rx_to_can(&s, 1u, &r);
  CHECK(r.btn_events == 0x01u);
  remote_rx_tx_failed(&s, &r);
  (void)feed_pkt(&s, pkt(0, 0, 0, 0, 0u, 0x04u, 0u), 2u);
  remote_rx_to_can(&s, 3u, &r);
  CHECK(r.btn_events == 0x05u);
}

/* E-STOP anche se i comandi si perdono: basta il periodico */
static void test_estop_periodic(void)
{
  RemoteRx s;
  CanRemoteCmd r;
  remote_rx_init(&s);
  (void)feed_pkt(&s, pkt(0, 0, 0, 0, 0u, 0u, MODE_FLAG_ESTOP), 20u);
  remote_rx_to_can(&s, 21u, &r);
  CHECK((r.mode & CAN_REM_MODE_ESTOP) != 0u);
}

/* Gli altri comandi aggiornano il modo subito */
static void test_other_cmds(void)
{
  RemoteRx s;
  CanRemoteCmd r;
  remote_rx_init(&s);
  (void)feed_pkt(&s, pkt(0, 0, 0, 0, 0u, 0u, MODE_FLAG_ESTOP), 0u);
  CHECK(feed_cmd(&s, cmd(SUP_CMD_ESTOP_RECOVERY, 0u), 1u) == 1);
  CHECK(feed_cmd(&s, cmd(SUP_CMD_SET_DRIVE_MODE, DRIVE_MODE_AUTOPILOT), 2u) == 1);
  CHECK(feed_cmd(&s, cmd(SUP_CMD_SET_REVERSE_MODE, REV_MODE_ROTATE_180), 3u) == 1);
  CHECK(feed_cmd(&s, cmd(SUP_CMD_ROTATE_180, 180u), 4u) == 1);
  remote_rx_to_can(&s, 5u, &r);
  CHECK(r.mode == (uint8_t)(CAN_REM_MODE_AUTOPILOT | CAN_REM_MODE_REV_ROT180 |
                            CAN_REM_MODE_PIVOT_180));
  CHECK(feed_cmd(&s, cmd(SUP_CMD_SET_DRIVE_MODE, DRIVE_MODE_MANUAL), 6u) == 1);
  CHECK(feed_cmd(&s, cmd(SUP_CMD_SET_REVERSE_MODE, REV_MODE_DIRECT), 7u) == 1);
  remote_rx_to_can(&s, 8u, &r);
  CHECK(r.mode == CAN_REM_MODE_PIVOT_180);
  CHECK(s.cmds == 6u);
}

/* Un comando non rinfresca il link: senza periodici LINK_OK resta a 0 */
static void test_cmd_does_not_refresh_link(void)
{
  RemoteRx s;
  CanRemoteCmd r;
  remote_rx_init(&s);
  (void)feed_cmd(&s, cmd(SUP_CMD_SET_DRIVE_MODE, DRIVE_MODE_AUTOPILOT), 0u);
  remote_rx_to_can(&s, 1u, &r);
  CHECK((r.flag & CAN_REM_FLAG_LINK_OK) == 0u);
  CHECK(r.mode == 0u);
}

int main(void)
{
  test_mode_bits_match_controller();
  test_no_packet_yet();
  test_periodic_to_can();
  test_axis_clamp();
  test_events_accumulate_once();
  test_timeout_clears();
  test_packet_newer_than_now();
  test_bad_packets();
  test_estop_cmd();
  test_estop_periodic();
  test_estop_cmd_with_stale_link();
  test_events_restored_after_tx_fail();
  test_other_cmds();
  test_cmd_does_not_refresh_link();
  if (failures == 0) {
    printf("ALL PASS\n");
    return 0;
  }
  printf("%d FAILED\n", failures);
  return 1;
}
