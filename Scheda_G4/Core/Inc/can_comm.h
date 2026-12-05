/**
 * @file    can_comm.h
 * @brief   Formato dei frame CAN e controllo del numero di sequenza.
 *          Non usa la HAL, così si può provare anche sul PC.
 */
#ifndef CAN_COMM_H
#define CAN_COMM_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define CAN_ID_HB_H7      0x020u  /**< heartbeat H7 */
#define CAN_ID_HB_G4      0x021u  /**< heartbeat G4 */
#define CAN_ID_MOTOR_CMD  0x030u  /**< comando motori, master -> ESP32 -> G0 */
#define CAN_ID_G0_STATUS  0x050u  /**< stato G0, ESP32 -> H7, G4 */
#define CAN_COMM_DLC      8u

/** Contatori di ricezione di un mittente. */
typedef struct
{
  uint8_t  seen;      /**< 0 finché non arriva il primo frame */
  uint8_t  last_seq;
  uint32_t rx_ok;     /**< frame ricevuti */
  uint32_t rx_lost;   /**< frame persi */
  uint32_t rx_dup;    /**< frame arrivati due volte */
} CanSeqTrack;

/**
 * @brief Prepara gli 8 byte dell'heartbeat (0x020 / 0x021).
 *
 * B0-1 v_ref, B2-3 w_ref (0 nel test), B4 flag (bit7 lasciato libero per
 * la parità, che fa un altro compito), B5 k, B6 seq, B7 mode.
 */
void can_comm_pack_hb(uint8_t out[8], uint8_t k, uint8_t seq, uint8_t mode);

/** Numero di sequenza del frame: sta sempre in B6. */
uint8_t can_comm_seq(const uint8_t data[8]);

/** Aggiorna i contatori con il seq appena ricevuto. */
void can_seq_update(CanSeqTrack *t, uint8_t seq);

#ifdef __cplusplus
}
#endif

#endif /* CAN_COMM_H */
