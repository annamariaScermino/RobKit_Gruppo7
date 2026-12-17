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

/* CRC-8/AUTOSAR, poli 0x2F: tabella da 256 byte, const quindi in flash */
static const uint8_t crc8_table[256] =
{
  0x00u, 0x2Fu, 0x5Eu, 0x71u, 0xBCu, 0x93u, 0xE2u, 0xCDu,
  0x57u, 0x78u, 0x09u, 0x26u, 0xEBu, 0xC4u, 0xB5u, 0x9Au,
  0xAEu, 0x81u, 0xF0u, 0xDFu, 0x12u, 0x3Du, 0x4Cu, 0x63u,
  0xF9u, 0xD6u, 0xA7u, 0x88u, 0x45u, 0x6Au, 0x1Bu, 0x34u,
  0x73u, 0x5Cu, 0x2Du, 0x02u, 0xCFu, 0xE0u, 0x91u, 0xBEu,
  0x24u, 0x0Bu, 0x7Au, 0x55u, 0x98u, 0xB7u, 0xC6u, 0xE9u,
  0xDDu, 0xF2u, 0x83u, 0xACu, 0x61u, 0x4Eu, 0x3Fu, 0x10u,
  0x8Au, 0xA5u, 0xD4u, 0xFBu, 0x36u, 0x19u, 0x68u, 0x47u,
  0xE6u, 0xC9u, 0xB8u, 0x97u, 0x5Au, 0x75u, 0x04u, 0x2Bu,
  0xB1u, 0x9Eu, 0xEFu, 0xC0u, 0x0Du, 0x22u, 0x53u, 0x7Cu,
  0x48u, 0x67u, 0x16u, 0x39u, 0xF4u, 0xDBu, 0xAAu, 0x85u,
  0x1Fu, 0x30u, 0x41u, 0x6Eu, 0xA3u, 0x8Cu, 0xFDu, 0xD2u,
  0x95u, 0xBAu, 0xCBu, 0xE4u, 0x29u, 0x06u, 0x77u, 0x58u,
  0xC2u, 0xEDu, 0x9Cu, 0xB3u, 0x7Eu, 0x51u, 0x20u, 0x0Fu,
  0x3Bu, 0x14u, 0x65u, 0x4Au, 0x87u, 0xA8u, 0xD9u, 0xF6u,
  0x6Cu, 0x43u, 0x32u, 0x1Du, 0xD0u, 0xFFu, 0x8Eu, 0xA1u,
  0xE3u, 0xCCu, 0xBDu, 0x92u, 0x5Fu, 0x70u, 0x01u, 0x2Eu,
  0xB4u, 0x9Bu, 0xEAu, 0xC5u, 0x08u, 0x27u, 0x56u, 0x79u,
  0x4Du, 0x62u, 0x13u, 0x3Cu, 0xF1u, 0xDEu, 0xAFu, 0x80u,
  0x1Au, 0x35u, 0x44u, 0x6Bu, 0xA6u, 0x89u, 0xF8u, 0xD7u,
  0x90u, 0xBFu, 0xCEu, 0xE1u, 0x2Cu, 0x03u, 0x72u, 0x5Du,
  0xC7u, 0xE8u, 0x99u, 0xB6u, 0x7Bu, 0x54u, 0x25u, 0x0Au,
  0x3Eu, 0x11u, 0x60u, 0x4Fu, 0x82u, 0xADu, 0xDCu, 0xF3u,
  0x69u, 0x46u, 0x37u, 0x18u, 0xD5u, 0xFAu, 0x8Bu, 0xA4u,
  0x05u, 0x2Au, 0x5Bu, 0x74u, 0xB9u, 0x96u, 0xE7u, 0xC8u,
  0x52u, 0x7Du, 0x0Cu, 0x23u, 0xEEu, 0xC1u, 0xB0u, 0x9Fu,
  0xABu, 0x84u, 0xF5u, 0xDAu, 0x17u, 0x38u, 0x49u, 0x66u,
  0xFCu, 0xD3u, 0xA2u, 0x8Du, 0x40u, 0x6Fu, 0x1Eu, 0x31u,
  0x76u, 0x59u, 0x28u, 0x07u, 0xCAu, 0xE5u, 0x94u, 0xBBu,
  0x21u, 0x0Eu, 0x7Fu, 0x50u, 0x9Du, 0xB2u, 0xC3u, 0xECu,
  0xD8u, 0xF7u, 0x86u, 0xA9u, 0x64u, 0x4Bu, 0x3Au, 0x15u,
  0x8Fu, 0xA0u, 0xD1u, 0xFEu, 0x33u, 0x1Cu, 0x6Du, 0x42u
};

uint8_t can_comm_crc8_buf(const uint8_t *buf, uint32_t len)
{
  uint8_t crc = 0xFFu;
  uint32_t i;
  for (i = 0u; i < len; i++)
  {
    crc = crc8_table[(uint8_t)(crc ^ buf[i])];
  }
  return (uint8_t)(crc ^ 0xFFu);
}

uint8_t can_comm_crc8(uint16_t id, const uint8_t data[8])
{
  uint8_t buf[2u + CAN_COMM_B_CRC];
  uint32_t i;
  buf[0] = (uint8_t)(id >> 8);
  buf[1] = (uint8_t)(id & 0xFFu);
  for (i = 0u; i < CAN_COMM_B_CRC; i++)
  {
    buf[2u + i] = data[i];
  }
  return can_comm_crc8_buf(buf, (uint32_t)sizeof(buf));
}

uint8_t can_comm_crc_ok(uint16_t id, const uint8_t data[8])
{
  uint8_t calc = can_comm_crc8(id, data);
  return (calc == data[CAN_COMM_B_CRC]) ? 1u : 0u;
}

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
  out[CAN_COMM_B_CRC] = can_comm_crc8(CAN_ID_MOTOR_CMD, out);
}

void can_comm_pack_stop(uint8_t out[8], uint8_t cause, uint8_t sender, uint8_t seq)
{
  clear8(out);
  out[0]        = cause;
  out[B_SENDER] = sender;
  out[B_SEQ]    = seq;
  out[CAN_COMM_B_CRC] = can_comm_crc8(CAN_ID_STOP, out);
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
  out[5]       = (uint8_t)((r->btn_events & 0x07u) |
                           ((r->mode & 0x0Fu) << CAN_REM_MODE_SHIFT));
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
  r->btn_events = (uint8_t)(data[5] & 0x07u);
  r->mode       = (uint8_t)((data[5] >> CAN_REM_MODE_SHIFT) & 0x0Fu);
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
  out[CAN_COMM_B_CRC] = can_comm_crc8(CAN_ID_MOTOR_STATUS, out);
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
