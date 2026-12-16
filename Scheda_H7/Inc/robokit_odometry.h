/**
  ******************************************************************************
  * @file    robokit_odometry.h
  * @brief   Odometria Midpoint (Runge-Kutta del 2° ordine) per cinematica
  *          differenziale con fusione complementare dell'heading MotionEC.
  *          C99 puro, nessuna dipendenza da HAL o FreeRTOS.
  *
  *          Equazioni Midpoint al passo dt:
  *            ds_L = v_L * dt,  ds_R = v_R * dt
  *            ds   = (ds_R + ds_L) / 2
  *            dth  = (ds_R - ds_L) / L
  *            x   += ds * cos(theta + dth_eff / 2)
  *            y   += ds * sin(theta + dth_eff / 2)
  *            theta = wrap_pi(theta + dth_eff)
  ******************************************************************************
  */

#ifndef ROBOKIT_ODOMETRY_H
#define ROBOKIT_ODOMETRY_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>
#include "robokit_kinematics.h"

#ifndef ODOM_EC_FUSION_ALPHA
#define ODOM_EC_FUSION_ALPHA  0.05f   /**< Peso fusione MotionEC per passo a 50 Hz (tau ~ 0.4 s) */
#endif

#ifndef ODOM_MAX_DT_S
#define ODOM_MAX_DT_S         0.50f   /**< dt massimo accettabile per passo di integrazione [s] */
#endif

typedef struct
{
  float track_width_m;    /**< Carreggiata L [m] */
  float ec_fusion_alpha;  /**< Guadagno fusione complementare MotionEC in [0, 1] */
  float max_dt_s;         /**< Passo temporale massimo valido [s] */
} OdometryConfig;

typedef struct
{
  OdometryConfig cfg;
  float    x_m;                 /**< Posizione X mondo [m] */
  float    y_m;                 /**< Posizione Y mondo [m] */
  float    theta_rad;           /**< Orientamento fuso (-pi, pi] [rad] */
  float    theta_odom_rad;      /**< Orientamento da soli encoder (-pi, pi] [rad] */
  float    theta_ec_rel_rad;    /**< Heading MotionEC relativo alla posa iniziale (-pi, pi] [rad] */
  float    theta_ec_offset_rad; /**< Offset magnetico agganciato al primo campione valido [rad] */
  float    v_mps;               /**< Velocita' lineare misurata [m/s] */
  float    w_rad_s;             /**< Velocita' angolare misurata da encoder [rad/s] */
  float    total_dist_m;        /**< Distanza totale percorsa [m] */
  uint8_t  ec_offset_latched;   /**< 1 dopo il primo campione MotionEC valido */
  uint8_t  ec_fused_active;     /**< 1 se nell'ultimo passo MotionEC ha contribuito */
  uint32_t steps;               /**< Passi di integrazione eseguiti */
} OdometryState;

/**
  * @brief  Normalizza un angolo in (-pi, pi] rad.
  */
float Odometry_WrapPi(float angle_rad);

/**
  * @brief  Carica la configurazione di default dell'odometria.
  */
void Odometry_DefaultConfig(OdometryConfig *cfg);

/**
  * @brief  Inizializza lo stato odometrico nell'origine (0, 0, 0).
  *         Se cfg == NULL usa i valori di default.
  */
void Odometry_Init(OdometryState *st, const OdometryConfig *cfg);

/**
  * @brief  Reimposta la posa (x, y, theta) e sgancia l'offset MotionEC.
  */
void Odometry_ResetPose(OdometryState *st, float x_m, float y_m, float theta_rad);

/**
  * @brief  Esegue un passo di integrazione Midpoint (RK2) fuso con MotionEC.
  * @param  st         Stato odometrico.
  * @param  v_l_mps    Velocita' misurata ruota sinistra [m/s].
  * @param  v_r_mps    Velocita' misurata ruota destra [m/s].
  * @param  dt_s       Intervallo temporale [s].
  * @param  yaw_ec_rad Yaw assoluto da MotionEC [rad, CCW positivo].
  * @param  ec_valid   1 se yaw_ec_rad e' valido, 0 in caso di disturbo/indisponibilita'.
  * @retval 1 se il passo e' stato integrato, 0 se scartato (dt o input non validi).
  */
uint8_t Odometry_Update(OdometryState *st,
                        float v_l_mps, float v_r_mps,
                        float dt_s,
                        float yaw_ec_rad, uint8_t ec_valid);

#ifdef __cplusplus
}
#endif

#endif /* ROBOKIT_ODOMETRY_H */
