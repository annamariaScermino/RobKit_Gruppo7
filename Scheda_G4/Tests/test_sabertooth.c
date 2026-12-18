/**
 * @file    test_sabertooth.c
 * @brief   Test sul PC del Sabertooth in Packetized Serial (sabertooth.c)
 *          con una HAL UART finta.
 */
#include <stdio.h>
#include <math.h>
#include "sabertooth.h"
#include "usart.h"

UART_HandleTypeDef hlpuart1 = { 1 };

static uint8_t  tx[256];
static unsigned tx_len;
static uint32_t tick;
static int      fails;

HAL_StatusTypeDef HAL_UART_Transmit(UART_HandleTypeDef *h, const uint8_t *data,
                                    uint16_t len, uint32_t timeout)
{
  (void)timeout;
  if (!h->ready) return HAL_ERROR;
  for (uint16_t i = 0; i < len && tx_len < sizeof tx; i++) tx[tx_len++] = data[i];
  return HAL_OK;
}
uint32_t HAL_GetTick(void) { return tick; }
void HAL_Delay(uint32_t ms) { tick += ms; }

#define CHECK(c) do { if (!(c)) { printf("FALLITO riga %d: %s\n", __LINE__, #c); fails++; } } while (0)

static int packet_is(const uint8_t *p, uint8_t cmd, uint8_t data)
{
  return p[0] == 128u && p[1] == cmd && p[2] == data &&
         p[3] == (uint8_t)((128u + cmd + data) & 0x7Fu);
}

int main(void)
{
  uint8_t pkt[4], cmd, data;

  /* esempio del manuale: indirizzo 130, comando 0, dato 64 -> checksum 66 */
  CHECK(Sabertooth_BuildPacket(130u, 0u, 64u, pkt) == 66u);
  CHECK(pkt[0] == 130u && pkt[1] == 0u && pkt[2] == 64u && pkt[3] == 66u);
  /* checksum sempre sotto 128 */
  CHECK(Sabertooth_BuildPacket(128u, 1u, 127u, pkt) == 0u);

  Sabertooth_DutyToCommand(1u, 100.0f, &cmd, &data);  CHECK(cmd == 0u && data == 127u);
  Sabertooth_DutyToCommand(1u, -100.0f, &cmd, &data); CHECK(cmd == 1u && data == 127u);
  Sabertooth_DutyToCommand(2u, 50.0f, &cmd, &data);   CHECK(cmd == 4u && data == 64u);
  Sabertooth_DutyToCommand(2u, -250.0f, &cmd, &data); CHECK(cmd == 5u && data == 127u);
  Sabertooth_DutyToCommand(1u, 0.0f, &cmd, &data);    CHECK(cmd == 0u && data == 0u);

  Sabertooth_DutyToCommand(1u, NAN, &cmd, &data); CHECK(cmd == 0u && data == 0u); /* NaN */

  /* accensione senza bloccare: niente fino a 1,5 s, poi 0xAA */
  tick = 100u;
  Sabertooth_Init();
  CHECK(tick == 100u);
  for (tick = 100u; tick < 1600u; tick += 10u) Sabertooth_Drive(50.0f, 50.0f);
  CHECK(tx_len == 0u);
  CHECK(g_sabertooth_stats.ready == 0u);
  Sabertooth_Drive(50.0f, 50.0f);            /* tick 1600 */
  CHECK(tx_len == 1u && tx[0] == 0xAAu);

  /* 0,5 s dopo: motori fermi e timeout 200 ms, ancora nessuna marcia */
  for (tick += 10u; tick < 2100u; tick += 10u) Sabertooth_Drive(50.0f, 50.0f);
  CHECK(tx_len == 1u);
  Sabertooth_Drive(50.0f, 50.0f);            /* tick 2100 */
  CHECK(tx_len == 1u + 3u * 4u);
  CHECK(packet_is(&tx[1], 0u, 0u));
  CHECK(packet_is(&tx[5], 4u, 0u));
  CHECK(packet_is(&tx[9], 14u, 2u));
  CHECK(g_sabertooth_stats.ready == 1u);

  /* marcia: M1 = sinistro, M2 = destro */
  tx_len = 0u;
  tick += 10u;
  Sabertooth_Drive(-20.0f, 40.0f);
  CHECK(tx_len == 8u);
  CHECK(packet_is(&tx[0], 1u, 25u));   /* sx -20 % */
  CHECK(packet_is(&tx[4], 4u, 51u));   /* dx +40 % */

  /* dopo 1 s rimanda 0xAA e timeout (Sabertooth riavviato da solo) */
  tx_len = 0u;
  tick += SABERTOOTH_SETTINGS_MS;
  Sabertooth_Drive(0.0f, 0.0f);
  CHECK(tx_len == 1u + 12u);
  CHECK(tx[0] == 0xAAu);
  CHECK(packet_is(&tx[1], 14u, 2u));
  CHECK(packet_is(&tx[5], 0u, 0u));
  CHECK(packet_is(&tx[9], 4u, 0u));

  /* tick a 32 bit che ricomincia da 0: l'avvio funziona lo stesso */
  tx_len = 0u;
  tick = 0xFFFFFF00u;
  Sabertooth_Init();
  tick += SABERTOOTH_BOOT_MS;
  Sabertooth_Drive(0.0f, 0.0f);
  CHECK(tx_len == 1u && tx[0] == 0xAAu);

  /* UART non pronta (es. Error_Handler prima dell'init): errori contati */
  hlpuart1.ready = 0;
  uint32_t before = g_sabertooth_stats.tx_err;
  Sabertooth_StopAll();
  CHECK(g_sabertooth_stats.tx_err == before + 2u);

  if (fails) { printf("%d controlli falliti\n", fails); return 1; }
  printf("test_sabertooth ok\n");
  return 0;
}
