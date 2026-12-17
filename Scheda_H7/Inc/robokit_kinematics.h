/**
  ******************************************************************************
  * @file    robokit_kinematics.h
  * @brief   Cinematica differenziale (modello uniciclo) per il rover.
  *          C99 puro, nessuna dipendenza da HAL o FreeRTOS.
  *
  *          Convenzioni:
  *          - v > 0: moto in avanti [m/s]
  *          - w > 0: rotazione antioraria (CCW vista dall'alto, svolta a sinistra) [rad/s]
  *          - v_R = v + (w * L) / 2,  v_L = v - (w * L) / 2
  *          - v   = (v_R + v_L) / 2,  w   = (v_R - v_L) / L
  *
  *          Tutti i parametri meccanici sono sovrascrivibili via #define prima
  *          dell'include o con flag -D del compilatore.
  ******************************************************************************
  */

#ifndef ROBOKIT_KINEMATICS_H
#define ROBOKIT_KINEMATICS_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>

/* ==================== PARAMETRI MECCANICI (CALIBRABILI) ==================== */

#ifndef ROVER_WHEEL_DIAMETER_M
#define ROVER_WHEEL_DIAMETER_M    0.063f   /**< Diametro ruota [m] (misurato: 6.3 cm) */
#endif

#ifndef ROVER_WHEEL_RADIUS_M
#define ROVER_WHEEL_RADIUS_M      (0.5f * ROVER_WHEEL_DIAMETER_M) /**< Raggio ruota [m] */
#endif

#ifndef ROVER_TRACK_WIDTH_M
#define ROVER_TRACK_WIDTH_M       0.192f   /**< Carreggiata L tra i centri ruota [m] (misurata: 19.2 cm) */
#endif

#ifndef ROVER_ENC_TICKS_PER_REV
#define ROVER_ENC_TICKS_PER_REV   1144.0f  /**< Impulsi encoder per giro ruota (x4, misurati: DX=1120, SX=1167) */
#endif

#ifndef ROVER_MAX_VEL_IMP_S
#define ROVER_MAX_VEL_IMP_S       1506.0f  /**< Limite G40 motore piu' lento [imp/s] */
#endif

#ifndef ROVER_PI
#define ROVER_PI                  3.14159265358979323846f
#endif

typedef struct
{
  float wheel_radius_m;   /**< Raggio ruota R [m] */
  float track_width_m;    /**< Carreggiata L [m] */
  float ticks_per_rev;    /**< Impulsi encoder per giro ruota [imp/giro] */
  float max_wheel_imp_s;  /**< Velocita' massima ruota [imp/s] */
} RoverKinematicsConfig;

/**
  * @brief  Carica i parametri meccanici di default (ROVER_*).
  */
void Kinematics_DefaultConfig(RoverKinematicsConfig *cfg);

/**
  * @brief  Converte velocita' lineare ruota [m/s] in [impulsi/s].
  */
float Kinematics_MpsToTicksPerSec(const RoverKinematicsConfig *cfg, float v_mps);

/**
  * @brief  Converte velocita' ruota [impulsi/s] in velocita' lineare [m/s].
  */
float Kinematics_TicksPerSecToMps(const RoverKinematicsConfig *cfg, float imp_s);

/**
  * @brief  Massima velocita' lineare [m/s] corrispondente a max_wheel_imp_s.
  */
float Kinematics_MaxLinearVelMps(const RoverKinematicsConfig *cfg);

/**
  * @brief  Massima velocita' angolare sul posto [rad/s] corrispondente a max_wheel_imp_s.
  */
float Kinematics_MaxAngularVelRadS(const RoverKinematicsConfig *cfg);

/**
  * @brief  Modello uniciclo (cinematica inversa): (v, w) -> (v_L, v_R) [m/s].
  *         Input o configurazione non validi producono (0, 0).
  */
void Kinematics_UnicycleToWheels(const RoverKinematicsConfig *cfg,
                                 float v_mps, float w_rad_s,
                                 float *v_l_mps, float *v_r_mps);

/**
  * @brief  Modello uniciclo con conversione in [imp/s] e saturazione proporzionale
  *         entro +-max_wheel_imp_s (preserva la curvatura w/v).
  * @retval 1 se e' intervenuta la saturazione, 0 altrimenti.
  */
uint8_t Kinematics_UnicycleToWheelTicks(const RoverKinematicsConfig *cfg,
                                        float v_mps, float w_rad_s,
                                        int16_t *v_sx_imp_s, int16_t *v_dx_imp_s);

/**
  * @brief  Cinematica diretta: (v_L, v_R) [m/s] -> (v [m/s], w [rad/s]).
  *         Input o configurazione non validi producono (0, 0).
  */
void Kinematics_WheelsToUnicycle(const RoverKinematicsConfig *cfg,
                                 float v_l_mps, float v_r_mps,
                                 float *v_mps, float *w_rad_s);

#ifdef __cplusplus
}
#endif

#endif /* ROBOKIT_KINEMATICS_H */
