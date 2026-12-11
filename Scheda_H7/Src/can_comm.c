/**
 * @file    can_comm.c
 * @brief   Formato dei frame CAN e controllo del numero di sequenza.
 */
#include "can_comm.h"

#define B_FLAG     4u
#define HB_B_K     5u
#define B_SENDER   5u   /* 0x010, 0x030: id del mittente */
#define B_ECHO     5u   /* 0x050: seq dell'ultimo 0x030 */
#define B_SEQ      6u
#define HB_B_MODE  7u

static void clear8(uint8_t out[8])
{
  uint32_t i;
  for (i = 0u; i < CAN_COMM_DLC; i++)
  {
    out[i] = 0u;
  }
}

void can_comm_pack_hb(uint8_t out[8], uint8_t k, uint8_t seq, uint8_t mode)
{
  clear8(out);
  out[HB_B_K]    = k;
  out[B_SEQ]     = seq;
  out[HB_B_MODE] = mode;
}

/* int16 little-endian: byte basso in p[0] */
static void put_i16(uint8_t *p, int16_t v)
{
  p[0] = (uint8_t)((uint16_t)v & 0xFFu);
  p[1] = (uint8_t)((uint16_t)v >> 8);
}

static int16_t get_i16(const uint8_t *p)
{
  return (int16_t)(uint16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8));
}

void can_comm_pack_motor_cmd(uint8_t out[8], const CanMotorCmd *c, uint8_t seq)
{
  clear8(out);
  put_i16(&out[0], c->v_sx);
  put_i16(&out[2], c->v_dx);
  out[B_FLAG]   = c->flag;
  out[B_SENDER] = c->master_id;
  out[B_SEQ]    = seq;
}

void can_comm_unpack_motor_cmd(const uint8_t data[8], CanMotorCmd *c)
{
  c->v_sx      = get_i16(&data[0]);
  c->v_dx      = get_i16(&data[2]);
  c->flag      = data[B_FLAG];
  c->master_id = data[B_SENDER];
}

void can_comm_pack_remote(uint8_t out[8], const CanRemoteCmd *r, uint8_t seq)
{
  out[0] = (uint8_t)r->j1_x;
  out[1] = (uint8_t)r->j1_y;
  out[2] = (uint8_t)r->j2_x;
  out[3] = (uint8_t)r->j2_y;
  out[B_FLAG]  = r->flag;
  out[5]       = r->btn_events;
  out[B_SEQ]   = seq;
  out[7]       = r->age_10ms;
}

void can_comm_unpack_remote(const uint8_t data[8], CanRemoteCmd *r)
{
  r->j1_x       = (int8_t)data[0];
  r->j1_y       = (int8_t)data[1];
  r->j2_x       = (int8_t)data[2];
  r->j2_y       = (int8_t)data[3];
  r->flag       = data[B_FLAG];
  r->btn_events = data[5];
  r->age_10ms   = data[7];
}

void can_comm_pack_motor_status(uint8_t out[8], const CanMotorStatus *s, uint8_t seq)
{
  clear8(out);
  put_i16(&out[0], s->vel_sx);
  put_i16(&out[2], s->vel_dx);
  out[B_FLAG] = s->flag;
  out[B_ECHO] = s->echo;
  out[B_SEQ]  = seq;
}

void can_comm_unpack_motor_status(const uint8_t data[8], CanMotorStatus *s)
{
  s->vel_sx = get_i16(&data[0]);
  s->vel_dx = get_i16(&data[2]);
  s->flag   = data[B_FLAG];
  s->echo   = data[B_ECHO];
}

uint8_t can_comm_seq(const uint8_t data[8])
{
  return data[B_SEQ];
}

/**
 * @brief Conta i frame ricevuti, persi e doppi di un mittente.
 *
 * Ogni mittente numera i suoi frame 0, 1, 2, ... 255, 0, 1, ...
 * Se dopo il 10 arriva il 13, vuol dire che 11 e 12 sono andati persi.
 * Se arriva di nuovo lo stesso numero è un doppione: si conta e si scarta.
 * Il risultato della sottrazione viene tagliato a 8 bit (uint8_t), così
 * il conto gira come il numero di sequenza: 255 -> 0 non è una perdita,
 * 250 -> 2 sono 7 frame persi.
 *
 * Limite: vale per buchi corti. Se si perdono più di 255 frame di fila
 * (scheda staccata per più di circa 5 s) o se il mittente si riavvia e
 * riparte da 0, il numero dei persi non è affidabile.
 */
void can_seq_update(CanSeqTrack *t, uint8_t seq)
{
  if (t->seen == 0u)
  {
    t->seen = 1u;
  }
  else if (seq == t->last_seq)
  {
    t->rx_dup++;
    return;
  }
  else
  {
    /* frame saltati tra last_seq e seq, modulo 256 */
    t->rx_lost += (uint8_t)(seq - t->last_seq - 1u);
  }
  t->last_seq = seq;
  t->rx_ok++;
}
