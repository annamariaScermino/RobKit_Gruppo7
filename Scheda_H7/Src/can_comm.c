/**
 * @file    can_comm.c
 * @brief   Formato dei frame CAN e controllo del numero di sequenza.
 */
#include "can_comm.h"

#define HB_B_FLAG  4u
#define HB_B_K     5u
#define B_SEQ      6u
#define HB_B_MODE  7u

void can_comm_pack_hb(uint8_t out[8], uint8_t k, uint8_t seq, uint8_t mode)
{
  uint32_t i;
  for (i = 0u; i < CAN_COMM_DLC; i++)
  {
    out[i] = 0u;
  }
  out[HB_B_K]    = k;
  out[B_SEQ]     = seq;
  out[HB_B_MODE] = mode;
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
