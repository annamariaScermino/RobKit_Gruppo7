/**
  ******************************************************************************
  * @file    robokit_motion_ec.h
  * @brief   Wrapper per la libreria ST MotionEC (eCompass Sensor Fusion)
  *          su Scheda H7 (STM32H725 + LSM6DSV16BX + LIS2MDL).
  *
  *          Convenzioni:
  *          - Frame corpo rover: X avanti, Y sinistra, Z su.
  *          - Frame MotionEC (ENU): [0]=East (-Y corpo), [1]=North (+X corpo), [2]=Up (+Z corpo).
  *          - heading_deg: prua bussola in [0, 360) deg, crescente in senso orario (CW da Nord).
  *          - yaw_rad: orientamento robotico in (-pi, pi] rad, crescente in senso antiorario (CCW).
  *
  *          Nota STM32H7: Robokit_MotionEC_Init abilita il clock della periferica
  *          CRC hardware (__HAL_RCC_CRC_CLK_ENABLE) richiesto da MotionEC_Initialize.
  ******************************************************************************
  */

#ifndef ROBOKIT_MOTION_EC_H
#define ROBOKIT_MOTION_EC_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>

/*
 * Mappatura assi magnetometro (LIS2MDL) -> frame corpo rover (X avanti, Y sinistra, Z su).
 * Sovrascrivibile con #define prima dell'include o -D se il montaggio differisce.
 */
#ifndef ROBOKIT_MAG_BODY_X
#define ROBOKIT_MAG_BODY_X(mx, my, mz)  (mx)
#endif
#ifndef ROBOKIT_MAG_BODY_Y
#define ROBOKIT_MAG_BODY_Y(mx, my, mz)  (my)
#endif
#ifndef ROBOKIT_MAG_BODY_Z
#define ROBOKIT_MAG_BODY_Z(mx, my, mz)  (mz)
#endif

#define ROBOKIT_MEC_VER_LEN  36u

typedef struct
{
  uint8_t  initialized;
  uint8_t  valid;               /**< 1 se l'ultimo passo ha prodotto un heading valido */
  float    freq_hz;             /**< Frequenza di campionamento configurata [Hz] */
  float    heading_deg;         /**< Heading bussola tilt-compensated [0, 360) deg (CW) */
  float    yaw_rad;             /**< Yaw robotico (-pi, pi] rad (CCW positivo) */
  float    euler_deg[3];        /**< [0]=Yaw, [1]=Pitch, [2]=Roll [deg] da MotionEC */
  float    quaternion[4];       /**< Quaternione ENU [x, y, z, w] */
  float    i_gyro_dps[3];       /**< Giroscopio virtuale MotionEC [dps] */
  float    gravity_g[3];        /**< Vettore gravita' stimato [g] */
  float    linear_g[3];         /**< Accelerazione lineare stimata [g] */
  uint32_t run_count;           /**< Numero di esecuzioni valide */
  char     lib_version[ROBOKIT_MEC_VER_LEN];
} Robokit_MotionEC_State;

/**
  * @brief  Inizializza MotionEC (e abilita il clock CRC su STM32H7).
  * @param  st      Stato del wrapper.
  * @param  freq_hz Frequenza di esecuzione prevista [Hz] (es. 50.0f).
  */
void Robokit_MotionEC_Init(Robokit_MotionEC_State *st, float freq_hz);

/**
  * @brief  Esegue un passo di Sensor Fusion MotionEC (acc + mag calibrato).
  * @param  st          Stato del wrapper.
  * @param  acc_body_g  Accelerazione nel frame corpo [g] (X avanti, Y sinistra, Z su).
  * @param  mag_body_uT Campo magnetico calibrato hard-iron nel frame corpo [uT].
  * @param  dt_s        Passo temporale dal passo precedente [s].
  * @param  acc_valid   1 se accelerometro valido.
  * @param  mag_valid   1 se magnetometro valido e non disturbato.
  * @retval 1 se heading/yaw aggiornati e validi, 0 altrimenti.
  */
uint8_t Robokit_MotionEC_Update(Robokit_MotionEC_State *st,
                                const float acc_body_g[3],
                                const float mag_body_uT[3],
                                float dt_s,
                                uint8_t acc_valid,
                                uint8_t mag_valid);

#ifdef __cplusplus
}
#endif

#endif /* ROBOKIT_MOTION_EC_H */
