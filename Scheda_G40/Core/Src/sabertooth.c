/**
 * @file    sabertooth.c
 * @brief   Sabertooth 2x12 in Packetized Serial su LPUART1.
 */
#include "sabertooth.h"
#include "usart.h"

volatile SabertoothStats g_sabertooth_stats;

/* Avvio senza bloccare il ciclo: attesa boot, 0xAA, attesa, poi comandi */
typedef enum
{
  ST_WAIT_BOOT = 0,
  ST_WAIT_AUTOBAUD,
  ST_READY
} SabertoothState;

static SabertoothState state;
static uint32_t state_tick;
static uint32_t last_settings_tick;

static void SendAutobaud(void)
{
  uint8_t autobaud = SABERTOOTH_AUTOBAUD_BYTE;

  if (HAL_UART_Transmit(&hlpuart1, &autobaud, 1u, SABERTOOTH_UART_TIMEOUT_MS) != HAL_OK)
  {
    g_sabertooth_stats.tx_err++;
  }
}

static void SendPacket(uint8_t command, uint8_t data)
{
  uint8_t pkt[SABERTOOTH_PACKET_LEN];

  (void)Sabertooth_BuildPacket(SABERTOOTH_ADDRESS, command, data, pkt);
  if (HAL_UART_Transmit(&hlpuart1, pkt, SABERTOOTH_PACKET_LEN,
                        SABERTOOTH_UART_TIMEOUT_MS) == HAL_OK)
  {
    g_sabertooth_stats.packets++;
  }
  else
  {
    g_sabertooth_stats.tx_err++;
  }
}

static void SendSettings(void)
{
  SendPacket(SABERTOOTH_CMD_SERIAL_TIMEOUT, SABERTOOTH_TIMEOUT_100MS);
}

uint8_t Sabertooth_BuildPacket(uint8_t address, uint8_t command, uint8_t data,
                               uint8_t out[SABERTOOTH_PACKET_LEN])
{
  uint8_t checksum = (uint8_t)((address + command + data) & 0x7Fu);

  out[0] = address;
  out[1] = command;
  out[2] = data;
  out[3] = checksum;
  return checksum;
}

void Sabertooth_DutyToCommand(uint8_t motor, float duty,
                              uint8_t *command, uint8_t *data)
{
  uint8_t backward = (duty < 0.0f) ? 1u : 0u;
  float mag = backward ? -duty : duty;

  if (mag != mag)
  {
    mag = 0.0f;          /* NaN: motore fermo */
  }
  else if (mag > 100.0f)
  {
    mag = 100.0f;
  }
  *data = (uint8_t)(mag * 1.27f + 0.5f);   /* 100 % -> 127 */

  if (motor == 1u)
  {
    *command = backward ? SABERTOOTH_CMD_M1_BACKWARD : SABERTOOTH_CMD_M1_FORWARD;
  }
  else
  {
    *command = backward ? SABERTOOTH_CMD_M2_BACKWARD : SABERTOOTH_CMD_M2_FORWARD;
  }
}

void Sabertooth_Init(void)
{
  state = ST_WAIT_BOOT;
  state_tick = HAL_GetTick();
  g_sabertooth_stats.ready = 0u;
}

void Sabertooth_Drive(float duty_sx, float duty_dx)
{
  uint8_t cmd;
  uint8_t data;
  uint32_t now = HAL_GetTick();

  switch (state)
  {
    case ST_WAIT_BOOT:
      /* Il Sabertooth si accende insieme alla G40: lascia che finisca di partire */
      if ((now - state_tick) >= SABERTOOTH_BOOT_MS)
      {
        SendAutobaud();
        state = ST_WAIT_AUTOBAUD;
        state_tick = now;
      }
      return;

    case ST_WAIT_AUTOBAUD:
      if ((now - state_tick) >= SABERTOOTH_AUTOBAUD_WAIT_MS)
      {
        Sabertooth_StopAll();
        SendSettings();
        last_settings_tick = now;
        state = ST_READY;
        g_sabertooth_stats.ready = 1u;
      }
      return;

    case ST_READY:
    default:
      break;
  }

  /* Se il Sabertooth si è riavviato da solo (calo della batteria) ha perso
   * autobaud e timeout: si rimandano tutti e due. Per un Sabertooth già
   * agganciato 0xAA è un indirizzo diverso dal suo e viene ignorato. */
  if ((now - last_settings_tick) >= SABERTOOTH_SETTINGS_MS)
  {
    last_settings_tick = now;
    SendAutobaud();
    SendSettings();
  }

  Sabertooth_DutyToCommand(1u, duty_sx, &cmd, &data);   /* M1 = sinistro */
  SendPacket(cmd, data);
  Sabertooth_DutyToCommand(2u, duty_dx, &cmd, &data);   /* M2 = destro */
  SendPacket(cmd, data);
}

void Sabertooth_StopAll(void)
{
  SendPacket(SABERTOOTH_CMD_M1_FORWARD, 0u);
  SendPacket(SABERTOOTH_CMD_M2_FORWARD, 0u);
}
