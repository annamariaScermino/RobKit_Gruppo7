/**
  ******************************************************************************
  * @file    robokit_tof_test.h
  * @brief   Test al banco (STM32CubeIDE Live Watch + opzionale log CSV) e
  *          controllo soglie per il sensore Time-of-Flight VL53L8CX (8x8)
  *          su Scheda H7 (SPI3).
  *
  *          Tutte le soglie e i parametri di ROI/debounce sono definiti come
  *          costanti (#ifndef ... #define ...) nella sezione sottostante per
  *          poterli modificare rapidamente in un unico punto (o via -D).
  *          Tutte le letture, le matrici 8x8, i contatori e gli allarmi sono
  *          esposti nella variabile globale volatile g_h7_tof.
  ******************************************************************************
  */

#ifndef ROBOKIT_TOF_TEST_H
#define ROBOKIT_TOF_TEST_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stddef.h>
#include <stdint.h>
#include "robokit_tof.h"

/*
 * Log CSV su USART3 VCP disabilitato di default: OS_Task_Snsr usa gia' huart3
 * per g_h7_sensors. Abilitare (1) solo se SENSORS_TEST_VCP_LOG e' 0.
 */
#ifndef TOF_TEST_VCP_LOG
#ifdef STM32H725xx
#define TOF_TEST_VCP_LOG             1
#else
#define TOF_TEST_VCP_LOG             0
#endif
#endif

/* ==================== PARAMETRI E SOGLIE (MODIFICABILI) ==================== */

/* --- Configurazione sensore VL53L8CX --- */
#ifndef H7_TOF_RESOLUTION
#define H7_TOF_RESOLUTION            VL53L8CX_RESOLUTION_8X8 /**< 8x8 (64 zone) o 4x4 (16 zone) */
#endif
#ifndef H7_TOF_FREQ_HZ
#define H7_TOF_FREQ_HZ               10u      /**< Frequenza ranging [Hz] (1..15 per 8x8, 1..60 per 4x4) */
#endif
#ifndef H7_TOF_INIT_RETRY_MS
#define H7_TOF_INIT_RETRY_MS         1000u    /**< Intervallo tentativi reinizializzazione [ms] */
#endif

/* --- Filtri validita' misura per singola zona --- */
#ifndef H7_TOF_MIN_VALID_MM
#define H7_TOF_MIN_VALID_MM          20       /**< Distanza minima valida [mm] (filtra crosstalk/0) */
#endif
#ifndef H7_TOF_MAX_VALID_MM
#define H7_TOF_MAX_VALID_MM          4000     /**< Distanza massima valida [mm] (range nominale VL53L8CX) */
#endif
#ifndef H7_TOF_MAX_SIGMA_MM
#define H7_TOF_MAX_SIGMA_MM          100u     /**< Max incertezza range_sigma_mm [mm] (0 = disabilita filtro) */
#endif

/* --- Geometria ROI e settori spaziali (griglia 8x8: righe 0..7, colonne 0..7) --- */
#ifndef H7_TOF_ROI_ROW_MIN
#define H7_TOF_ROI_ROW_MIN           0u       /**< Prima riga attiva in ROI (0 = alto) */
#endif
#ifndef H7_TOF_ROI_ROW_MAX
#define H7_TOF_ROI_ROW_MAX           4u       /**< Ultima riga attiva in ROI (esclude righe 5..7 che vedono pavimento a 114-237 mm) */
#endif
#ifndef H7_TOF_LEFT_COL_MAX
#define H7_TOF_LEFT_COL_MAX          1u       /**< Settore Sinistra: col [0 .. H7_TOF_LEFT_COL_MAX] */
#endif
#ifndef H7_TOF_RIGHT_COL_MIN
#define H7_TOF_RIGHT_COL_MIN         6u       /**< Settore Destra:   col [H7_TOF_RIGHT_COL_MIN .. dim-1]; Centro in mezzo */
#endif
#ifndef H7_TOF_MIN_ZONES_TRIGGER
#define H7_TOF_MIN_ZONES_TRIGGER     2u       /**< Minimo numero di zone ROI sotto soglia per scarto rumore 1-pixel */
#endif

/* --- Soglie distanza per MSF con isteresi [mm] --- */
#ifndef H7_TOF_WARN_ENTER_MM
#define H7_TOF_WARN_ENTER_MM         1000     /**< Ingresso warning/rallentamento ostacolo [mm] */
#endif
#ifndef H7_TOF_WARN_EXIT_MM
#define H7_TOF_WARN_EXIT_MM          1150     /**< Uscita warning ostacolo (isteresi +150 mm) [mm] */
#endif
#ifndef H7_TOF_STOP_ENTER_MM
#define H7_TOF_STOP_ENTER_MM         350      /**< Ingresso STOP emergenza ostacolo [mm] */
#endif
#ifndef H7_TOF_STOP_EXIT_MM
#define H7_TOF_STOP_EXIT_MM          450      /**< Uscita STOP emergenza ostacolo (isteresi +100 mm) [mm] */
#endif
#ifndef H7_TOF_SIDE_WARN_MM
#define H7_TOF_SIDE_WARN_MM          500      /**< Prossimita' laterale (settori Sinistra / Destra) [mm] */
#endif
#ifndef H7_TOF_FRONT_STOP_ENTER_MM
#define H7_TOF_FRONT_STOP_ENTER_MM   150      /**< Arresto/inversione Front (col 2..5) <= 15 cm [mm] */
#endif
#ifndef H7_TOF_FRONT_STOP_EXIT_MM
#define H7_TOF_FRONT_STOP_EXIT_MM    200      /**< Uscita arresto Front (isteresi +50 mm) [mm] */
#endif
#ifndef H7_TOF_SIDE_FREE_MIN_MM
#define H7_TOF_SIDE_FREE_MIN_MM      250      /**< Distanza minima lato per scelta Left/Right [mm] */
#endif

/* --- Cliff Detection su righe basse pavimento (righe 5..7, colonne 2..5) --- */
#ifndef H7_TOF_CLIFF_ROW_MIN
#define H7_TOF_CLIFF_ROW_MIN         5u       /**< Prima riga fascia pavimento */
#endif
#ifndef H7_TOF_CLIFF_ROW_MAX
#define H7_TOF_CLIFF_ROW_MAX         7u       /**< Ultima riga fascia pavimento */
#endif
#ifndef H7_TOF_CLIFF_COL_MIN
#define H7_TOF_CLIFF_COL_MIN         2u       /**< Prima colonna fascia pavimento (allineata a Front) */
#endif
#ifndef H7_TOF_CLIFF_COL_MAX
#define H7_TOF_CLIFF_COL_MAX         5u       /**< Ultima colonna fascia pavimento (allineata a Front) */
#endif
#ifndef H7_TOF_CLIFF_ENTER_MM
#define H7_TOF_CLIFF_ENTER_MM        250      /**< Soglia Cliff Detection > 25 cm [mm] */
#endif
#ifndef H7_TOF_CLIFF_EXIT_MM
#define H7_TOF_CLIFF_EXIT_MM         220      /**< Rientro pavimento sicuro <= 22 cm (isteresi) [mm] */
#endif
#ifndef H7_TOF_CLIFF_MIN_ZONES
#define H7_TOF_CLIFF_MIN_ZONES       2u       /**< Minimo zone fascia cliff oltre soglia (scarta 1-pixel) */
#endif
#ifndef H7_TOF_DEBOUNCE_CLIFF_FRAMES
#define H7_TOF_DEBOUNCE_CLIFF_FRAMES 2u       /**< 200 ms a 10 Hz */
#endif

/* Codifica percorso libero (best_free_side) per FSM Simulink */
#define H7_TOF_FREE_NONE             0u       /**< Entrambi i lati bloccati (< H7_TOF_SIDE_FREE_MIN_MM) */
#define H7_TOF_FREE_LEFT             1u       /**< Settore Sinistra (col 0..1) piu' libero */
#define H7_TOF_FREE_RIGHT            2u       /**< Settore Destra (col 6..7) piu' libero */

/* --- Debounce temporale (a 10 Hz: 1 frame = 100 ms) e timeout stale --- */
#ifndef H7_TOF_DEBOUNCE_WARN_FRAMES
#define H7_TOF_DEBOUNCE_WARN_FRAMES  2u       /**< 200 ms a 10 Hz */
#endif
#ifndef H7_TOF_DEBOUNCE_STOP_FRAMES
#define H7_TOF_DEBOUNCE_STOP_FRAMES  2u       /**< 200 ms a 10 Hz */
#endif
#ifndef H7_TOF_DEBOUNCE_FAULT_ERRORS
#define H7_TOF_DEBOUNCE_FAULT_ERRORS 5u       /**< Errori SPI/frame consecutivi prima di TOF_FAULT */
#endif
#ifndef H7_TOF_STALE_TIMEOUT_MS
#define H7_TOF_STALE_TIMEOUT_MS      500u     /**< Timeout assenza nuovi frame validi [ms] */
#endif

/* ==================== BITMASK FLAG E ALLARMI ==================== */

/* Bitmask diagnostica istantanea in g_h7_tof.sanity_flags (0 = tutto regolare) */
#define H7_TOF_FLAG_NOT_READY        (1u << 0) /**< VL53L8CX non inizializzato */
#define H7_TOF_FLAG_COMM_ERR         (1u << 1) /**< Errore SPI / ULD != VL53L8CX_STATUS_OK */
#define H7_TOF_FLAG_FRAME_STALE      (1u << 2) /**< Nessun frame nuovo oltre H7_TOF_STALE_TIMEOUT_MS */
#define H7_TOF_FLAG_NO_VALID_TARGET  (1u << 3) /**< Nessuna zona valida nella ROI (campo libero > 4 m o ostruzione) */
#define H7_TOF_FLAG_CORRUPTED_FRAME  (1u << 4) /**< Header/footer frame non coerenti (VL53L8CX_STATUS_CORRUPTED_FRAME) */
#define H7_TOF_FLAG_LASER_SAFETY     (1u << 5) /**< Fault laser safety (VL53L8CX_STATUS_LASER_SAFETY) */

/* Bitmask allarmi operativi debounced per la MSF in g_h7_tof.alarm_flags */
#define H7_TOF_ALARM_FAULT           (1u << 0) /**< Guasto ToF: init fallito, errori SPI ripetuti, stale o laser safety */
#define H7_TOF_ALARM_OBSTACLE_WARN   (1u << 1) /**< Ostacolo in fascia warning/rallentamento (con isteresi e debounce) */
#define H7_TOF_ALARM_OBSTACLE_STOP   (1u << 2) /**< Ostacolo in fascia STOP emergenza (con isteresi e debounce) */
#define H7_TOF_ALARM_LEFT_CLOSE      (1u << 3) /**< Settore sinistro < H7_TOF_SIDE_WARN_MM */
#define H7_TOF_ALARM_CENTER_CLOSE    (1u << 4) /**< Settore centrale < H7_TOF_WARN_ENTER_MM */
#define H7_TOF_ALARM_RIGHT_CLOSE     (1u << 5) /**< Settore destro   < H7_TOF_SIDE_WARN_MM */
#define H7_TOF_ALARM_FRONT_STOP      (1u << 6) /**< Settore Front (col 2..5) <= H7_TOF_FRONT_STOP_ENTER_MM (15 cm) */
#define H7_TOF_ALARM_CLIFF_FRONT     (1u << 7) /**< Cliff Detection righe 5..7 > H7_TOF_CLIFF_ENTER_MM (25 cm) */

typedef struct
{
  /* Diagnostica inizializzazione e stato driver */
  uint8_t  init_done;              /**< 1 se VL53L8CX inizializzato e in ranging */
  uint8_t  init_stage;             /**< Fase raggiunta: 1=reset/probe, 2=alive, 3=init, 4=res, 5=freq, 6=mode, 7=start, 8=OK */
  uint8_t  init_status;            /**< Codice VL53L8CX_STATUS_* dell'ultimo tentativo di init */
  uint8_t  last_status;            /**< Codice VL53L8CX_STATUS_* dell'ultima operazione */
  uint8_t  last_err_status;        /**< Ultimo codice errore != 0 (sticky, non sovrascritto da poll OK) */
  uint8_t  dev_id;                 /**< Device ID letto da SPI3 (atteso 0xF0 = 240) */
  uint8_t  rev_id;                 /**< Revision ID letto da SPI3 (atteso 0x0C = 12) */
  uint32_t spi_error_code;         /**< hspi3.ErrorCode rilevato durante init/lettura */
  uint32_t data_read_size;         /**< Dimensione frame SPI letta dal driver [byte] (~528 B) */
  uint16_t last_header_id;         /**< Header ID dell'ultimo frame letto (deve == last_footer_id) */
  uint16_t last_footer_id;         /**< Footer ID dell'ultimo frame letto */
  uint8_t  resolution;             /**< Risoluzione attiva (16 = 4x4, 64 = 8x8) */
  uint8_t  freq_hz;                /**< Frequenza configurata [Hz] */
  int8_t   silicon_temp_degc;      /**< Temperatura interna silicio VL53L8CX [degC] */
  uint32_t init_retries;           /**< Tentativi di reinizializzazione automatica */

  /* Contatori e temporizzazione */
  uint32_t step_count;             /**< Passi eseguiti dal task */
  uint32_t frame_ok;               /**< Frame validi acquisiti */
  uint32_t frame_err;              /**< Errori totali di polling o lettura frame */
  uint32_t err_drdy_count;         /**< Errori in Robokit_ToF_IsDataReady */
  uint32_t err_read_count;         /**< Errori in Robokit_ToF_Read */
  uint32_t not_ready_polls;        /**< Polling con data_ready == 0 (normale tra due frame) */
  uint32_t frame_period_ms;        /**< Periodo misurato tra due frame consecutivi [ms] (~67 ms a 15 Hz) */

  /* Riepilogo distanze [mm] (-1 = nessun target valido) */
  int16_t  global_min_mm;          /**< Minimo globale su tutte le zone (via Robokit_ToF_GetMinDistanceMm) */
  int16_t  roi_min_mm;             /**< Minimo stretto nella ROI attiva */
  int16_t  roi_robust_min_mm;      /**< K-esimo minimo nella ROI (K = H7_TOF_MIN_ZONES_TRIGGER) */
  uint8_t  min_zone_row;           /**< Riga della zona piu' vicina in ROI */
  uint8_t  min_zone_col;           /**< Colonna della zona piu' vicina in ROI */
  int16_t  left_min_mm;            /**< Minimo robusto (K-esimo) settore Sinistra in ROI [mm] */
  int16_t  center_min_mm;          /**< Minimo robusto (K-esimo) settore Centro in ROI [mm] */
  int16_t  right_min_mm;           /**< Minimo robusto (K-esimo) settore Destra in ROI [mm] */
  int16_t  row_min_mm[8];          /**< Minimo per singola riga (utile per individuare riflessioni pavimento) */
  int16_t  col_min_mm[8];          /**< Minimo per singola colonna */

  /* Conteggi zone valide e sotto soglia */
  uint8_t  valid_zones_count;      /**< Zone valide totali (0..64) */
  uint8_t  roi_valid_count;        /**< Zone valide nella ROI */
  uint8_t  close_zones_warn;       /**< Zone valide in ROI < H7_TOF_WARN_ENTER_MM */
  uint8_t  close_zones_stop;       /**< Zone valide in ROI < H7_TOF_STOP_ENTER_MM */

  /* Matrici complete 8x8 per ispezione al banco in Live Watch */
  int16_t  dist_mm[8][8];          /**< Distanza valida [mm] per zona (-1 se non valida) */
  uint8_t  status[8][8];           /**< target_status ULD (5 e 9 = valido, 255 = nessun target) */
  uint8_t  reflectance[8][8];      /**< Riflettanza stimata [%] */
  uint16_t sigma_mm[8][8];         /**< Incertezza range_sigma_mm [mm] */

  /* Flag istantanei e allarmi debounced */
  uint8_t  sanity_flags;
  uint8_t  alarm_flags;

  /* Segnali di percezione pronti per FSM Simulink (MSF_H7) */
  int16_t  cliff_dist_mm;          /**< Distanza massima valida vista nella fascia pavimento 5..7 (-1 = vuoto) */
  uint8_t  cliff_trigger_zones;    /**< Zone fascia pavimento > 250 mm o senza target */
  uint8_t  front_stop_flag;        /**< 1 se Front (col 2..5) <= 15 cm (debounced + isteresi) */
  uint8_t  tof_cliff_front_flag;   /**< 1 se Cliff Detection > 25 cm attiva (debounced + isteresi) */
  uint8_t  best_free_side;         /**< H7_TOF_FREE_NONE / H7_TOF_FREE_LEFT / H7_TOF_FREE_RIGHT */

  /* Comandi azionabili da Live Watch (scrivere 1, si auto-azzerano) */
  uint8_t  cmd_reset_stats;
  uint8_t  cmd_reinit;
} H7TofTestState;

extern volatile H7TofTestState g_h7_tof;

/**
  * @brief  Inizializza il sensore VL53L8CX e lo stato Live Watch g_h7_tof.
  */
void Robokit_ToFTest_Init(void);

/**
  * @brief  Esegue un passo di polling, estrazione 8x8 e controllo soglie MSF.
  * @param  now_ms Timestamp corrente in ms (es. HAL_GetTick()).
  */
void Robokit_ToFTest_Step(uint32_t now_ms);

/**
  * @brief  Azzera contatori, temporizzazione e allarmi (mantiene il sensore attivo).
  */
void Robokit_ToFTest_ResetStats(void);

/**
  * @brief  Formatta i principali valori correnti di g_h7_tof come riga CSV:
  *         "T,t_ms,global_min,roi_min,robust_min,left,center,right,valid_cnt,roi_cnt,sanity,alarm,frame_err,r0..r7,c0..c7\r\n"
  * @retval Numero di byte scritti (0 in caso di errore o buffer insufficiente).
  */
int Robokit_ToFTest_FormatCsv(uint32_t now_ms, char *buf, size_t buf_size);

/**
  * @brief  Formatta la matrice completa 8x8 dist_mm come riga CSV:
  *         "M,t_ms,d00,d01,...,d77\r\n"
  * @retval Numero di byte scritti (0 in caso di errore o buffer insufficiente).
  */
int Robokit_ToFTest_FormatMatrixCsv(uint32_t now_ms, char *buf, size_t buf_size);

#ifdef __cplusplus
}
#endif

#endif /* ROBOKIT_TOF_TEST_H */
