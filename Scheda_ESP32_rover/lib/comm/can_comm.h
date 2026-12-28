/**
 * @file    can_comm.h
 * @brief   Formato dei frame CAN e controllo del numero di sequenza.
 *          Non usa la HAL, così si può provare anche sul PC.
 *
 * Stesso file in tutte le schede (H7, G4, G40, ESP32): se si cambia qui,
 * va copiato uguale nelle altre.
 *
 * CAN classico 500 kbit/s, ID standard, sempre 8 byte. ID più basso = più
 * prioritario. I numeri a 16 bit sono little-endian (byte basso prima).
 * In ogni frame B6 è il seq del mittente; nei byte di flag il bit7 resta
 * libero per la parità.
 */
#ifndef CAN_COMM_H
#define CAN_COMM_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define CAN_ID_STOP          0x010u  /**< stop motori, supervisore -> G40 */
#define CAN_ID_HB_H7         0x020u  /**< heartbeat H7 */
#define CAN_ID_HB_G4         0x021u  /**< heartbeat G4 */
#define CAN_ID_MOTOR_CMD     0x030u  /**< riferimenti velocità, H7 -> G40 */
#define CAN_ID_REMOTE_CMD    0x040u  /**< radiocomando, ESP32 -> H7, G4 */
#define CAN_ID_MOTOR_STATUS  0x050u  /**< stato motori, G40 -> H7, G4 */
#define CAN_COMM_DLC         8u

/*
 * 0x010: lo manda il supervisore attivo: H7 se è sana, G4 se l'H7 è
 * morta. B0 causa (libera), B5 id del mittente, B6 seq, B7 CRC, il resto 0.
 * La G40 resta ferma finché non riceve un 0x030 con REARM a 1 ed ENABLE
 * a 0: il master deve "riarmare" i motori di proposito, dopo aver visto
 * il flag STOP nello 0x050. Un 0x030 normale non cancella lo stop.
 */

/* Flag in B4 di 0x030 */
#define CAN_CMD_FLAG_ENABLE      0x01u  /**< 0: riferimenti ignorati, motori fermi */
#define CAN_CMD_FLAG_REARM       0x02u  /**< cancella lo stop; vale solo con ENABLE a 0 */
#define CAN_CMD_FLAG_DEGRADED    0x04u  /**< B4 bit 2: profilo PID degradato (allineato a H7/G4_B3 .slx) */

/* Flag in B4 di 0x040 */
#define CAN_REM_FLAG_LINK_OK     0x01u  /**< ESP-NOW vivo (pacchetto recente) */
#define CAN_REM_FLAG_J1_SW       0x02u
#define CAN_REM_FLAG_J2_SW       0x04u
#define CAN_REM_FLAG_BTN_SHIFT   3u     /**< BTN1..BTN3 nei bit 3..5 */

/* Campo mode di 0x040: stato del radiocomando, in B5 bit 3..6 */
#define CAN_REM_MODE_REV_ROT180  0x01u  /**< P2: retromarcia con rotazione di 180° */
#define CAN_REM_MODE_ESTOP       0x02u  /**< P3: E-STOP, il supervisore manda lo 0x010 */
#define CAN_REM_MODE_PIVOT_180   0x04u  /**< rotazione di 180° sul posto richiesta */
#define CAN_REM_MODE_AUTOPILOT   0x08u  /**< P1: 0 = MANUALE, 1 = AUTOPILOT */
#define CAN_REM_MODE_SHIFT       3u

/* Flag in B4 di 0x050 */
#define CAN_MST_FLAG_ENABLE      0x01u  /**< riferimenti dal CAN applicati */
#define CAN_MST_FLAG_STOP        0x02u  /**< stop 0x010 attivo */
#define CAN_MST_FLAG_TIMEOUT     0x04u  /**< nessun 0x030 da troppo tempo */
#define CAN_MST_FLAG_MOTOR_FAULT 0x08u  /**< B4 bit 3: fault locale motore/encoder G40 (allineato a H7/G4_B1 .slx) */

/** Contatori di ricezione di un mittente. */
typedef struct
{
  uint8_t  seen;      /**< 0 finché non arriva il primo frame */
  uint8_t  last_seq;
  uint32_t rx_ok;     /**< frame ricevuti */
  uint32_t rx_lost;   /**< frame persi */
  uint32_t rx_dup;    /**< frame arrivati due volte */
} CanSeqTrack;

/** Contenuto di 0x030. */
typedef struct
{
  int16_t v_sx;       /**< riferimento motore sinistro [impulsi/s] */
  int16_t v_dx;       /**< riferimento motore destro [impulsi/s] */
  uint8_t flag;       /**< CAN_CMD_FLAG_* */
  uint8_t master_id;
} CanMotorCmd;

/** Contenuto di 0x040. */
typedef struct
{
  int8_t  j1_x;       /**< assi joystick in percento, -100 .. +100 */
  int8_t  j1_y;
  int8_t  j2_x;
  int8_t  j2_y;
  uint8_t flag;       /**< CAN_REM_FLAG_* */
  uint8_t btn_events; /**< bit 0..2: pressioni BTN1..BTN3 dall'ultimo frame */
  uint8_t age_10ms;   /**< età dell'ultimo pacchetto ESP-NOW, in 10 ms (255 = vecchio) */
  uint8_t mode;       /**< CAN_REM_MODE_* (stato del radiocomando) */
} CanRemoteCmd;

/** Contenuto di 0x050. */
typedef struct
{
  int16_t vel_sx;     /**< velocità misurata sinistra [impulsi/s] */
  int16_t vel_dx;     /**< velocità misurata destra [impulsi/s] */
  uint8_t flag;       /**< CAN_MST_FLAG_* */
  uint8_t echo;       /**< seq dell'ultimo 0x030 ricevuto */
} CanMotorStatus;

/**
 * @brief Prepara gli 8 byte dell'heartbeat (0x020 / 0x021).
 *
 * B0-1 v_ref, B2-3 w_ref (0 nel test), B4 flag (bit7 lasciato libero per
 * la parità, che fa un altro compito), B5 k, B6 seq, B7 mode.
 */
void can_comm_pack_hb(uint8_t out[8], uint8_t k, uint8_t seq, uint8_t mode);

/*
 * CRC end-to-end nei frame critici 0x010, 0x030, 0x050: B7 = CRC-8/AUTOSAR
 * (poli 0x2F, init 0xFF, xor finale 0xFF, check "123456789" = 0xDF)
 * calcolato su ID (byte alto, byte basso) e B0..B6. Mettere l'ID nel
 * calcolo fa scartare anche un frame finito sotto l'ID sbagliato.
 * Il CRC-15 del CAN protegge solo il filo: questo copre anche SPI
 * H7-MCP2515 e gli errori dentro le schede. Insieme a seq e timeout.
 */
#define CAN_COMM_B_CRC  7u

/** CRC-8/AUTOSAR su un buffer qualsiasi (tabella in flash). */
uint8_t can_comm_crc8_buf(const uint8_t *buf, uint32_t len);

/** CRC di un frame critico: su ID e B0..B6. */
uint8_t can_comm_crc8(uint16_t id, const uint8_t data[8]);

/** 1 se B7 coincide col CRC ricalcolato (confronto esplicito), 0 se no. */
uint8_t can_comm_crc_ok(uint16_t id, const uint8_t data[8]);

/**
 * @brief 0x010: B0 causa, B5 id del mittente, B6 seq, B7 CRC.
 */
void can_comm_pack_stop(uint8_t out[8], uint8_t cause, uint8_t sender, uint8_t seq);

/**
 * @brief 0x030: B0-1 v_sx, B2-3 v_dx, B4 flag, B5 master_id, B6 seq,
 *        B7 CRC.
 */
void can_comm_pack_motor_cmd(uint8_t out[8], const CanMotorCmd *c, uint8_t seq);
void can_comm_unpack_motor_cmd(const uint8_t data[8], CanMotorCmd *c);

/**
 * @brief 0x040: B0 j1_x, B1 j1_y, B2 j2_x, B3 j2_y, B4 flag,
 *        B5 btn_events (bit 0..2) e mode (bit 3..6), B6 seq, B7 age_10ms.
 */
void can_comm_pack_remote(uint8_t out[8], const CanRemoteCmd *r, uint8_t seq);
void can_comm_unpack_remote(const uint8_t data[8], CanRemoteCmd *r);

/**
 * @brief 0x050: B0-1 vel_sx, B2-3 vel_dx, B4 flag, B5 echo, B6 seq,
 *        B7 CRC.
 */
void can_comm_pack_motor_status(uint8_t out[8], const CanMotorStatus *s, uint8_t seq);
void can_comm_unpack_motor_status(const uint8_t data[8], CanMotorStatus *s);

/** Numero di sequenza del frame: sta sempre in B6. */
uint8_t can_comm_seq(const uint8_t data[8]);

/** Aggiorna i contatori con il seq appena ricevuto. */
void can_seq_update(CanSeqTrack *t, uint8_t seq);

#ifdef __cplusplus
}
#endif

#endif /* CAN_COMM_H */
