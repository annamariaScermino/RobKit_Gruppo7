/**
  ******************************************************************************
  * @file    robokit_heading_pid.h
  * @brief   Anello esterno Heading PID e Heading Controller (mantenimento prua
  *          e inseguimento angolo target) per compensazione del drift.
  *          C99 puro, nessuna dipendenza da HAL o FreeRTOS.
  ******************************************************************************
  */

#ifndef ROBOKIT_HEADING_PID_H
#define ROBOKIT_HEADING_PID_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>

/* ==================== PARAMETRI HEADING PID (TARABILI) ==================== */

#ifndef HEADING_PID_KP
#define HEADING_PID_KP                  2.50f   /**< Guadagno proporzionale [rad/s per rad] */
#endif
#ifndef HEADING_PID_KI
#define HEADING_PID_KI                  0.40f   /**< Guadagno integrale [rad/s per (rad*s)] */
#endif
#ifndef HEADING_PID_KD
#define HEADING_PID_KD                  0.15f   /**< Guadagno derivativo [s] */
#endif
#ifndef HEADING_PID_MAX_OMEGA_RAD_S
#define HEADING_PID_MAX_OMEGA_RAD_S     2.00f   /**< Saturazione uscita omega [rad/s] */
#endif
#ifndef HEADING_PID_MAX_INTEGRAL
#define HEADING_PID_MAX_INTEGRAL        0.50f   /**< Limite contributo integrale [rad/s] */
#endif
#ifndef HEADING_PID_DEADBAND_RAD
#define HEADING_PID_DEADBAND_RAD        0.015f  /**< Deadband errore angolare [rad] (~0.86 deg) */
#endif
#ifndef HEADING_PID_D_FILTER_TAU_S
#define HEADING_PID_D_FILTER_TAU_S      0.05f   /**< Costante di tempo filtro D su errore [s] */
#endif
#ifndef HEADING_CTRL_V_HOLD_MIN_MPS
#define HEADING_CTRL_V_HOLD_MIN_MPS     0.02f   /**< Velocita' minima per attivare heading-hold [m/s] */
#endif
#ifndef HEADING_CTRL_W_MANUAL_DB_RAD_S
#define HEADING_CTRL_W_MANUAL_DB_RAD_S  0.05f   /**< Soglia |w_cmd| per guida manuale in sterzata [rad/s] */
#endif

typedef struct
{
  float kp;
  float ki;
  float kd;
  float max_omega_rad_s;
  float max_integral;
  float deadband_rad;
  float d_filter_tau_s;
  float v_hold_min_mps;
  float w_manual_deadband_rad_s;
} HeadingPidConfig;

typedef struct
{
  HeadingPidConfig cfg;
  float   integral;         /**< Contributo integrale gia' moltiplicato per ki [rad/s] */
  float   prev_err_rad;     /**< Errore al passo precedente [rad] */
  float   d_filtered;       /**< Derivata filtrata dell'errore [rad/s] */
  float   last_err_rad;     /**< Ultimo errore angolare minimo [rad] */
  float   last_out_rad_s;   /**< Ultima uscita saturata [rad/s] */
  uint8_t has_prev;
} HeadingPidState;

typedef enum
{
  HEADING_MODE_OFF    = 0u, /**< PID disattivo: passa w_cmd direttamente */
  HEADING_MODE_HOLD   = 1u, /**< Mantiene la prua in rettilineo, passa w_cmd in curva */
  HEADING_MODE_TARGET = 2u  /**< Insegue esplicitamente target_yaw_rad */
} HeadingCtrlMode;

typedef struct
{
  HeadingPidState pid;
  HeadingCtrlMode mode;
  float   theta_ref_rad;    /**< Prua di riferimento attiva (-pi, pi] [rad] */
  uint8_t hold_locked;      /**< 1 quando HEADING_MODE_HOLD sta compensando il drift */
} HeadingCtrlState;

/**
  * @brief  Carica i parametri di default dell'Heading PID.
  */
void HeadingPid_DefaultConfig(HeadingPidConfig *cfg);

/**
  * @brief  Inizializza il regolatore Heading PID. Se cfg == NULL usa i default.
  */
void HeadingPid_Init(HeadingPidState *st, const HeadingPidConfig *cfg);

/**
  * @brief  Azzera stato interno (integratore, derivata, errore precedente).
  */
void HeadingPid_Reset(HeadingPidState *st);

/**
  * @brief  Calcola un passo del regolatore Heading PID.
  * @param  st               Stato PID.
  * @param  theta_ref_rad    Angolo desiderato [rad].
  * @param  theta_meas_rad   Angolo misurato/fuso [rad].
  * @param  w_meas_rad_s     Velocita' angolare misurata (gyro Z o odom) [rad/s].
  * @param  use_w_meas_for_d 1 per usare -kd * w_meas_rad_s (evita derivative kick),
  *                          0 per usare derivata filtrata dell'errore.
  * @param  dt_s             Passo temporale [s].
  * @retval Correzione di velocita' angolare omega [rad/s] saturata.
  */
float HeadingPid_Step(HeadingPidState *st,
                      float theta_ref_rad,
                      float theta_meas_rad,
                      float w_meas_rad_s,
                      uint8_t use_w_meas_for_d,
                      float dt_s);

/**
  * @brief  Inizializza l'Heading Controller (default: HEADING_MODE_HOLD).
  */
void HeadingCtrl_Init(HeadingCtrlState *ctrl, const HeadingPidConfig *cfg, HeadingCtrlMode mode);

/**
  * @brief  Cambia modalita' operativa resettando l'integratore quando opportuno.
  */
void HeadingCtrl_SetMode(HeadingCtrlState *ctrl, HeadingCtrlMode mode);

/**
  * @brief  Imposta un angolo target esplicito e attiva HEADING_MODE_TARGET.
  */
void HeadingCtrl_SetTargetYaw(HeadingCtrlState *ctrl, float target_yaw_rad);

/**
  * @brief  Calcola la velocita' angolare corretta da passare al modello uniciclo.
  */
float HeadingCtrl_Step(HeadingCtrlState *ctrl,
                       float v_cmd_mps,
                       float w_cmd_rad_s,
                       float theta_meas_rad,
                       float w_meas_rad_s,
                       uint8_t use_w_meas_for_d,
                       float dt_s);

#ifdef __cplusplus
}
#endif

#endif /* ROBOKIT_HEADING_PID_H */
