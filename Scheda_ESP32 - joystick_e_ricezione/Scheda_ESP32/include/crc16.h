#ifndef CRC16_H
#define CRC16_H

#include <stdint.h>
#include <stddef.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

#define CRC16_POLY      0x1021U
#define CRC16_INIT_VAL  0xFFFFU
#define CRC16_SIZE      2U

/**
 * @brief Inizializza la Lookup Table (chiamare una volta all'avvio nel main/setup).
 */
void crc16_init(void);

/**
 * @brief Calcola il CRC-16/CCITT-FALSE su un buffer di dati.
 * @param data   Puntatore al buffer del payload.
 * @param length Numero di byte del payload.
 * @return Valore CRC-16 calcolato.
 */
uint16_t crc16_calculate(const uint8_t *data, size_t length);

/**
 * @brief Calcola e accoda il CRC-16 (Big-Endian) in coda al buffer.
 * @note  Il buffer deve avere almeno (payload_len + CRC16_SIZE) byte allocati.
 * @param buffer      Buffer contenente il payload.
 * @param payload_len Lunghezza del solo payload in byte.
 * @return Lunghezza totale del pacchetto (payload_len + 2), oppure 0 se buffer è NULL.
 */
size_t crc16_append(uint8_t *buffer, size_t payload_len);

/**
 * @brief Verifica l'integrità del pacchetto ricevuto (Metodo A: confronto esplicito).
 * @param buffer    Buffer contenente payload + 2 byte di CRC in coda.
 * @param total_len Lunghezza totale del pacchetto ricevuto (inclusi i 2 byte di CRC).
 * @return true se il CRC corrisponde, false in caso di errore o parametri non validi.
 */
bool crc16_verify(const uint8_t *buffer, size_t total_len);

#ifdef __cplusplus
}
#endif

#endif /* CRC16_H */