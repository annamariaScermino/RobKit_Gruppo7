/**
 * @file    imu_tilt.h
 * @brief   Stima inclinazione IMU (Pitch e Roll) da accelerometro LSM6DSV16BX
 *          e gestione soglie EDC (arresto d'emergenza in salita, frenata dinamica in discesa).
 */
#ifndef IMU_TILT_H
#define IMU_TILT_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/** Soglia di beccheggio in salita oltre la quale scatta l'arresto d'emergenza [deg]. */
#define IMU_PITCH_UPHILL_ESTOP_DEG     (20.0f)

/** Soglia di beccheggio in discesa sotto la quale scatta la frenata dinamica [deg]. */
#define IMU_PITCH_DOWNHILL_BRAKE_DEG   (-20.0f)

/** Stato di sicurezza calcolato dall'inclinazione IMU. */
typedef enum
{
  IMU_TILT_OK = 0,            /**< Inclinazione entro i limiti [-20, +20] deg */
  IMU_TILT_DYNAMIC_BRAKE = 1, /**< Discesa (Pitch < -20 deg): frenata dinamica */
  IMU_TILT_EMERGENCY_STOP = 2 /**< Salita (Pitch > +20 deg): arresto d'emergenza */
} ImuTiltState_t;

/** Struttura con gli angoli stimati e lo stato di inclinazione. */
typedef struct
{
  float pitch_deg;      /**< Angolo di beccheggio [deg] (+ = salita, - = discesa) */
  float roll_deg;       /**< Angolo di rollio [deg] */
  ImuTiltState_t state; /**< Azione richiesta in base alle soglie EDC */
} ImuTilt_t;

/**
 * @brief  Calcola Pitch e Roll dai valori dell'accelerometro (in mg o m/s^2)
 *         e valuta le soglie EDC (+20 deg salita, -20 deg discesa).
 * @param  ax   Accelerazione asse X
 * @param  ay   Accelerazione asse Y
 * @param  az   Accelerazione asse Z
 * @param  out  Puntatore alla struttura risultato
 */
void ImuTilt_Update(float ax, float ay, float az, ImuTilt_t *out);

#ifdef __cplusplus
}
#endif

#endif /* IMU_TILT_H */
