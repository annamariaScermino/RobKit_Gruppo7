/**
  ******************************************************************************
  * @file    robokit_sensors_test.h
  * @brief   Test al banco (STM32CubeIDE Live Watch + log CSV su USART3 VCP) e
  *          controllo soglie per accelerometro, giroscopio (LSM6DSV16BX) e
  *          magnetometro (LIS2MDL) su Scheda H7.
  *
  *          Tutte le soglie e i parametri di calibrazione sono definiti come
  *          costanti (#ifndef ... #define ...) nella sezione sottostante per
  *          poterli modificare rapidamente in un unico punto (o via -D).
  *          Tutte le letture, i contatori e gli allarmi sono esposti nella
  *          variabile globale volatile g_h7_sensors.
  ******************************************************************************
  */

#ifndef ROBOKIT_SENSORS_TEST_H
#define ROBOKIT_SENSORS_TEST_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stddef.h>
#include <stdint.h>
#include "robokit_imu.h"
#include "robokit_accel.h"
#include "robokit_gyro.h"
#include "robokit_mag.h"

#ifndef SENSORS_TEST_VCP_LOG
#ifdef STM32H725xx
#define SENSORS_TEST_VCP_LOG  1
#else
#define SENSORS_TEST_VCP_LOG  0
#endif
#endif

#define H7_SNSR_I2C_SCAN_MAX        8u
#define H7_SNSR_INIT_RETRY_MS       500u

/* ==================== SOGLIE E CALIBRAZIONE (MODIFICABILI) ==================== */

/* --- Accelerometro (LSM6DSV16BX, FS +-2 g) --- */
#ifndef H7_ACC_FAULT_NORM_MIN_G
#define H7_ACC_FAULT_NORM_MIN_G       0.50f    /**< Sotto questa norma [g]: possibile guasto/caduta */
#endif
#ifndef H7_ACC_FAULT_NORM_MAX_G
#define H7_ACC_FAULT_NORM_MAX_G       1.95f    /**< Sopra questa norma [g]: saturazione FS +-2 g */
#endif
#ifndef H7_ACC_TILT_GATE_MIN_G
#define H7_ACC_TILT_GATE_MIN_G        0.92f    /**< Min |a| [g] per stima statica tilt valida */
#endif
#ifndef H7_ACC_TILT_GATE_MAX_G
#define H7_ACC_TILT_GATE_MAX_G        1.12f    /**< Max |a| [g] per stima statica tilt valida */
#endif
#ifndef H7_ACC_TILT_WARN_ENTER_DEG
#define H7_ACC_TILT_WARN_ENTER_DEG    25.0f    /**< Soglia ingresso warning inclinazione [deg] */
#endif
#ifndef H7_ACC_TILT_WARN_EXIT_DEG
#define H7_ACC_TILT_WARN_EXIT_DEG     20.0f    /**< Soglia uscita warning inclinazione (isteresi) [deg] */
#endif
#ifndef H7_ACC_TILT_STOP_DEG
#define H7_ACC_TILT_STOP_DEG          40.0f    /**< Soglia antiribaltamento STOP [deg] */
#endif
#ifndef H7_ACC_AZ_STOP_MIN_G
#define H7_ACC_AZ_STOP_MIN_G          0.70f    /**< Soglia antiribaltamento su az_g corpo [g] */
#endif

/* --- Giroscopio (LSM6DSV16BX, FS +-2000 dps) --- */
#ifndef H7_GYRO_BIAS_SAMPLES
#define H7_GYRO_BIAS_SAMPLES          50u      /**< Campioni a riposo per calibrazione bias (~1 s a 50 Hz) */
#endif
#ifndef H7_GYRO_BIAS_STILL_DPS
#define H7_GYRO_BIAS_STILL_DPS        5.0f     /**< Max |omega| [dps] per accettare campione in calibrazione */
#endif
#ifndef H7_GYRO_BIAS_MAX_VALID_DPS
#define H7_GYRO_BIAS_MAX_VALID_DPS    5.0f     /**< Bias massimo accettabile [dps]; oltre -> IMU_FAULT */
#endif
#ifndef H7_GYRO_DEADBAND_DPS
#define H7_GYRO_DEADBAND_DPS          1.2f     /**< Deadband [dps] dopo sottrazione bias (elimina deriva yaw) */
#endif
#ifndef H7_GYRO_STATIC_HIGH_DPS
#define H7_GYRO_STATIC_HIGH_DPS       5.0f     /**< Soglia movimento istantaneo in sanity_flags [dps] */
#endif
#ifndef H7_GYRO_OVERSPEED_DPS
#define H7_GYRO_OVERSPEED_DPS         220.0f   /**< Velocita' angolare anomala sul rover [dps] */
#endif

/* --- Magnetometro (LIS2MDL) --- */
#ifndef H7_MAG_HARD_IRON_ENABLE
#define H7_MAG_HARD_IRON_ENABLE       1u       /**< 1 = applica offset hard-iron sotto, 0 = raw */
#endif
#ifndef H7_MAG_OFFSET_X_UT
#define H7_MAG_OFFSET_X_UT            (-90.35f) /**< Offset hard-iron X [uT] da calibrazione banco */
#endif
#ifndef H7_MAG_OFFSET_Y_UT
#define H7_MAG_OFFSET_Y_UT            (-20.70f) /**< Offset hard-iron Y [uT] da calibrazione banco */
#endif
#ifndef H7_MAG_OFFSET_Z_UT
#define H7_MAG_OFFSET_Z_UT            (48.00f)  /**< Offset hard-iron Z [uT] da calibrazione banco */
#endif
#ifndef H7_MAG_VALID_MIN_UT
#define H7_MAG_VALID_MIN_UT           25.0f    /**< Min |B| calibrato [uT] valido per heading */
#endif
#ifndef H7_MAG_VALID_MAX_UT
#define H7_MAG_VALID_MAX_UT           60.0f    /**< Max |B| calibrato [uT] valido per heading */
#endif
#ifndef H7_MAG_FAULT_MIN_UT
#define H7_MAG_FAULT_MIN_UT           5.0f     /**< Sotto questa norma raw [uT]: sensore bloccato/guasto */
#endif
#ifndef H7_MAG_FAULT_MAX_UT
#define H7_MAG_FAULT_MAX_UT           4500.0f  /**< Sopra questa norma raw [uT]: saturazione LIS2MDL */
#endif

/* --- Debounce temporale (campioni consecutivi a 50 Hz: 10 = 200 ms) --- */
#ifndef H7_SNSR_DEBOUNCE_WARN_STEPS
#define H7_SNSR_DEBOUNCE_WARN_STEPS   10u      /**< 200 ms a 50 Hz */
#endif
#ifndef H7_SNSR_DEBOUNCE_STOP_STEPS
#define H7_SNSR_DEBOUNCE_STOP_STEPS   13u      /**< 260 ms a 50 Hz */
#endif

/* ==================== BITMASK FLAG E ALLARMI ==================== */

/* Bitmask istantanea in g_h7_sensors.sanity_flags (0 = tutto nei limiti a riposo) */
#define H7_SNSR_FLAG_IMU_ERR          (1u << 0)  /**< LSM6DSV16BX non pronto o errore lettura */
#define H7_SNSR_FLAG_MAG_ERR          (1u << 1)  /**< LIS2MDL non pronto o errore lettura */
#define H7_SNSR_FLAG_ACC_NORM_OUT     (1u << 2)  /**< |a| fuori da [H7_ACC_TILT_GATE_MIN_G, MAX_G] */
#define H7_SNSR_FLAG_GYRO_HIGH        (1u << 3)  /**< |omega| > H7_GYRO_STATIC_HIGH_DPS su almeno un asse */
#define H7_SNSR_FLAG_MAG_NORM_OUT     (1u << 4)  /**< |B| calibrato fuori da [H7_MAG_VALID_MIN_UT, MAX_UT] */

/* Bitmask allarmi operativi debounced in g_h7_sensors.alarm_flags */
#define H7_SNSR_ALARM_IMU_FAULT       (1u << 0)  /**< Guasto/saturazione accelerometro, bias gyro anomalo o errori I2C */
#define H7_SNSR_ALARM_MAG_FAULT       (1u << 1)  /**< Guasto/saturazione magnetometro o errori I2C */
#define H7_SNSR_ALARM_TILT_WARN       (1u << 2)  /**< Inclinazione oltre soglia warning (con isteresi) */
#define H7_SNSR_ALARM_TILT_STOP       (1u << 3)  /**< Rischio ribaltamento: trigger STOP 0x010 */
#define H7_SNSR_ALARM_GYRO_OVERSPEED  (1u << 4)  /**< Velocita' angolare |gz| oltre H7_GYRO_OVERSPEED_DPS */
#define H7_SNSR_ALARM_MAG_DISTURBED   (1u << 5)  /**< Campo magnetico disturbato: ignorare heading_deg */

typedef struct
{
  /* Diagnostica inizializzazione e scansione bus I2C1 */
  uint8_t  init_done;            /**< 1 se IMU e magnetometro sono entrambi pronti */
  uint8_t  imu_ready;            /**< 1 se LSM6DSV16BX (acc + gyro) inizializzato */
  uint8_t  mag_ready;            /**< 1 se LIS2MDL (mag) inizializzato */
  uint8_t  imu_addr;             /**< Indirizzo I2C 8-bit trovato (0xD7 o 0xD5, 0 se assente) */
  int32_t  acc_init_ret;         /**< Esito Robokit_Accel_Init (0 = OK, <0 = BSP_ERROR_*) */
  int32_t  gyro_init_ret;        /**< Esito Robokit_Gyro_Init  (0 = OK, <0 = BSP_ERROR_*) */
  int32_t  mag_init_ret;         /**< Esito Robokit_Mag_Init   (0 = OK, <0 = BSP_ERROR_*) */
  uint32_t init_retries;         /**< Tentativi di reinizializzazione automatica */
  uint8_t  i2c1_found_count;     /**< Numero di dispositivi trovati su I2C1 */
  uint8_t  i2c1_found_addr[H7_SNSR_I2C_SCAN_MAX]; /**< Indirizzi 7-bit (attesi 0x1E e 0x6A/0x6B) */

  /* Contatori campioni ed errori */
  uint32_t step_count;           /**< Passi eseguiti dal task (a 50 Hz sale di +50/s) */
  uint32_t acc_ok;
  uint32_t acc_err;
  uint32_t gyro_ok;
  uint32_t gyro_err;
  uint32_t mag_ok;
  uint32_t mag_err;
  uint32_t body_ok;
  uint32_t body_err;

  /* Accelerometro (LSM6DSV16BX) */
  Robokit_AccelAxes_t  acc_mg;       /**< [mg] frame sensore raw */
  Robokit_AccelAxesF_t acc_mps2;     /**< [m/s^2] frame sensore raw */
  float                acc_norm_g;   /**< Modulo |a| in g (atteso ~ 1.00 g da fermo) */
  float                roll_deg;     /**< Roll statico [deg] nel frame corpo */
  float                pitch_deg;    /**< Pitch statico [deg] nel frame corpo */
  uint8_t              tilt_valid;   /**< 1 se |a| in [H7_ACC_TILT_GATE_MIN_G, MAX_G] */

  /* Giroscopio (LSM6DSV16BX) */
  Robokit_GyroAxes_t   gyro_mdps;    /**< [mdps] frame sensore raw */
  Robokit_GyroAxesF_t  gyro_dps;     /**< [dps] frame sensore, compensato del bias se gyro_bias_ready==1 */
  Robokit_GyroAxesF_t  gyro_bias_dps;/**< Bias statico stimato all'avvio [dps] */
  uint8_t              gyro_bias_ready; /**< 1 dopo H7_GYRO_BIAS_SAMPLES campioni a riposo */
  float                gyro_peak_dps;/**< Picco |omega| osservato [dps] */
  float                yaw_int_deg;  /**< Integrale di gyro_dps.z [deg] (con deadband dopo calibrazione) */

  /* IMU nel frame corpo (mappatura ROBOKIT_IMU_BODY_X/Y/Z in robokit_imu.h) */
  Robokit_ImuBody_t    imu_body;     /**< ax/ay/az [g], gx/gy/gz [rad/s] */

  /* Magnetometro (LIS2MDL) */
  Robokit_MagAxes_t    mag_mgauss;   /**< [mGauss] raw */
  Robokit_MagAxesF_t   mag_uT;       /**< [uT] raw */
  float                mag_norm_uT;  /**< Modulo |B| raw in uT */
  Robokit_MagAxesF_t   mag_cal_uT;   /**< [uT] compensato hard-iron (o uguale a mag_uT se disabilitato) */
  float                mag_cal_norm_uT; /**< Modulo |B| calibrato in uT (atteso ~ 40-45 uT) */
  float                heading_deg;  /**< Prua magnetica [0, 360) deg (calcolata su mag_cal_uT) */
  uint8_t              mag_valid;    /**< 1 se mag_cal_norm_uT in [H7_MAG_VALID_MIN_UT, MAX_UT] */

  /* Stato Data-Ready, sanity istantanea e allarmi debounced */
  uint8_t  acc_drdy;
  uint8_t  gyro_drdy;
  uint8_t  mag_drdy;
  uint8_t  sanity_flags;
  uint8_t  alarm_flags;

  /* Comandi azionabili da Live Watch (scrivere 1, si auto-azzerano) */
  uint8_t  cmd_reset_stats;
  uint8_t  cmd_reinit;
} H7SensorsTestState;

extern volatile H7SensorsTestState g_h7_sensors;

/**
  * @brief  Scansiona I2C1 e inizializza accelerometro, giroscopio e magnetometro.
  */
void Robokit_SensorsTest_Init(void);

/**
  * @brief  Esegue un passo di acquisizione, calibrazione e controllo soglie.
  * @param  now_ms Timestamp corrente in ms (es. HAL_GetTick()).
  */
void Robokit_SensorsTest_Step(uint32_t now_ms);

/**
  * @brief  Azzera contatori, gyro_peak_dps, yaw_int_deg e allarmi (mantiene il bias gyro).
  */
void Robokit_SensorsTest_ResetStats(void);

/**
  * @brief  Formatta i valori correnti raw di g_h7_sensors come riga CSV:
  *         "S,t_ms,ax_mg,ay_mg,az_mg,gx_mdps,gy_mdps,gz_mdps,mx_mG,my_mG,mz_mG\r\n"
  * @retval Numero di byte scritti (0 in caso di errore o buffer insufficiente).
  */
int Robokit_SensorsTest_FormatCsv(uint32_t now_ms, char *buf, size_t buf_size);

#ifdef __cplusplus
}
#endif

#endif /* ROBOKIT_SENSORS_TEST_H */
