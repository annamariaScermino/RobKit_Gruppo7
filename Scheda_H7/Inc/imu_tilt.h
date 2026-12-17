/**
 * @file    imu_tilt.h
 * @brief   Stima inclinazione IMU (Pitch e Roll) da accelerometro LSM6DSV16BX
 *          e gestione soglie EDC (arresto d'emergenza in salita/rollio, frenata dinamica in discesa).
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

/** Soglia di rollio laterale oltre la quale scatta l'arresto d'emergenza [deg]. */
#define IMU_ROLL_ESTOP_DEG             (20.0f)

/** Cicli consecutivi richiesti per confermare l'evento (5 cicli @ 50 Hz = 100 ms). */
#define IMU_TILT_DEBOUNCE_CYCLES       (5u)

/** Stato di sicurezza calcolato dall'inclinazione IMU. */
typedef enum
{
  IMU_TILT_OK = 0,            /**< Inclinazione entro i limiti [-20, +20] deg */
  IMU_TILT_DYNAMIC_BRAKE = 1, /**< Discesa (Pitch < -20 deg): frenata dinamica */
  IMU_TILT_EMERGENCY_STOP = 2 /**< Salita (Pitch > +20 deg) o |Roll| > 20 deg: arresto d'emergenza */
} ImuTiltState_t;

/** Struttura con gli angoli stimati e lo stato istantaneo di inclinazione. */
typedef struct
{
  float pitch_deg;      /**< Angolo di beccheggio [deg] (+ = salita, - = discesa) */
  float roll_deg;       /**< Angolo di rollio [deg] */
  ImuTiltState_t state; /**< Azione richiesta sul singolo campione */
} ImuTilt_t;

/** Contesto per gating sulla norma e debounce temporale. */
typedef struct
{
  ImuTilt_t raw;                  /**< Ultima stima istantanea calcolata */
  ImuTiltState_t debounced_state; /**< Stato confermato dopo debounce */
  uint8_t estop_cnt;              /**< Contatore cicli consecutivi in E-STOP */
  uint8_t brake_cnt;              /**< Contatore cicli consecutivi in frenata dinamica */
} ImuTilt_Debounce_t;

/**
 * @brief  Calcola Pitch e Roll dai valori dell'accelerometro (nel frame corpo)
 *         e valuta le soglie EDC (Pitch > +20, Pitch < -20, |Roll| > 20 deg).
 * @param  ax   Accelerazione asse X corpo [g o mg]
 * @param  ay   Accelerazione asse Y corpo [g o mg]
 * @param  az   Accelerazione asse Z corpo [g o mg]
 * @param  out  Puntatore alla struttura risultato
 */
void ImuTilt_Update(float ax, float ay, float az, ImuTilt_t *out);

/**
 * @brief  Inizializza il contesto di debounce.
 */
void ImuTilt_DebounceInit(ImuTilt_Debounce_t *ctx);

/**
 * @brief  Aggiorna la stima tilt con gating sulla norma (tilt_valid) e debounce.
 * @param  ax          Accelerazione asse X corpo [g o mg]
 * @param  ay          Accelerazione asse Y corpo [g o mg]
 * @param  az          Accelerazione asse Z corpo [g o mg]
 * @param  tilt_valid  1 se |a| rientra nella finestra statica [0.92, 1.12] g, 0 altrimenti
 * @param  ctx         Contesto persistente di debounce
 * @return Stato confermato dopo debounce
 */
ImuTiltState_t ImuTilt_Step(float ax, float ay, float az, uint8_t tilt_valid, ImuTilt_Debounce_t *ctx);

#ifdef __cplusplus
}
#endif

#endif /* IMU_TILT_H */
