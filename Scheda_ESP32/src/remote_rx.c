/**
 * @file    remote_rx.c
 * @brief   ESP32 del rover: pacchetti ESP-NOW del radiocomando -> 0x040.
 */
#include <string.h>
#include "remote_rx.h"

void remote_rx_init(RemoteRx *s)
{
  memset(s, 0, sizeof *s);
}

/* Comando a evento: aggiorna subito il modo, il periodico dopo lo conferma */
static int apply_cmd(RemoteRx *s, const SupervisorCmdPacket *c, uint32_t now)
{
  switch (c->cmd)
  {
    case SUP_CMD_EMERGENCY_STOP:
      s->rx_ms = now;   /* l'E-STOP passa anche se i periodici erano persi */
      s->mode |= CAN_REM_MODE_ESTOP;
      s->mode &= (uint8_t)~CAN_REM_MODE_AUTOPILOT;   /* il radiocomando torna in MANUALE */
      break;
    case SUP_CMD_ESTOP_RECOVERY:
      s->mode &= (uint8_t)~CAN_REM_MODE_ESTOP;
      break;
    case SUP_CMD_SET_DRIVE_MODE:
      s->mode = (c->arg == (uint8_t)DRIVE_MODE_AUTOPILOT) ?
                (uint8_t)(s->mode | CAN_REM_MODE_AUTOPILOT) :
                (uint8_t)(s->mode & (uint8_t)~CAN_REM_MODE_AUTOPILOT);
      break;
    case SUP_CMD_SET_REVERSE_MODE:
      s->mode = (c->arg == (uint8_t)REV_MODE_ROTATE_180) ?
                (uint8_t)(s->mode | CAN_REM_MODE_REV_ROT180) :
                (uint8_t)(s->mode & (uint8_t)~CAN_REM_MODE_REV_ROT180);
      break;
    case SUP_CMD_ROTATE_180:
      s->mode |= CAN_REM_MODE_PIVOT_180;
      break;
    default:
      s->bad++;
      return -1;
  }
  s->cmds++;
  return 1;
}

int remote_rx_feed(RemoteRx *s, const uint8_t *data, int len, uint32_t now)
{
  if ((len == (int)sizeof(ControllerPacket)) && (data[0] == PACKET_MAGIC))
  {
    memcpy(&s->pkt, data, sizeof s->pkt);
    s->rx_ms = now;
    s->valid = 1u;
    s->events |= (uint8_t)(s->pkt.btn_events & 0x07u);   /* nessuna pressione si perde */
    s->mode = (uint8_t)(s->pkt.mode_flags & 0x0Fu);
    return 0;
  }
  if ((len == (int)sizeof(SupervisorCmdPacket)) && (data[0] == CMD_PACKET_MAGIC))
  {
    SupervisorCmdPacket c;
    memcpy(&c, data, sizeof c);
    return apply_cmd(s, &c, now);
  }
  s->bad++;
  return -1;
}

/* Asse da -JOY_SCALE_MAX..+JOY_SCALE_MAX a -100..+100 */
static int8_t axis_pct(int16_t v)
{
  int32_t p = ((int32_t)v * 100) / JOY_SCALE_MAX;
  if (p > 100)  { p = 100; }
  if (p < -100) { p = -100; }
  return (int8_t)p;
}

void remote_rx_to_can(RemoteRx *s, uint32_t now, CanRemoteCmd *out)
{
  /* pacchetto arrivato dopo il millis() letto dal chiamante: età 0 */
  uint32_t age = ((int32_t)(now - s->rx_ms) > 0) ? (now - s->rx_ms) : 0u;
  const ControllerPacket *p = &s->pkt;

  memset(out, 0, sizeof *out);
  if ((s->valid != 0u) && (age < REMOTE_RX_TIMEOUT_MS))
  {
    if ((s->mode & CAN_REM_MODE_ESTOP) == 0u)   /* in E-STOP assi a 0 */
    {
      out->j1_x = axis_pct(p->j1_x);
      out->j1_y = axis_pct(p->j1_y);
      out->j2_x = axis_pct(p->j2_x);
      out->j2_y = axis_pct(p->j2_y);
    }
    out->flag = (uint8_t)(CAN_REM_FLAG_LINK_OK |
                          (((p->sw_state & 0x01u) != 0u) ? CAN_REM_FLAG_J1_SW : 0u) |
                          (((p->sw_state & 0x02u) != 0u) ? CAN_REM_FLAG_J2_SW : 0u) |
                          ((p->btn_state & 0x07u) << CAN_REM_FLAG_BTN_SHIFT));
    out->btn_events = s->events;
    out->mode = s->mode;
  }
  s->events = 0u;
  out->age_10ms = (s->valid == 0u) ? 255u : (uint8_t)((age / 10u > 255u) ? 255u : age / 10u);
}

void remote_rx_tx_failed(RemoteRx *s, const CanRemoteCmd *sent)
{
  s->events |= (uint8_t)(sent->btn_events & 0x07u);
}
