/**
 * @file    sensor_fusion.h
 * @brief   Stima dello yaw (filtro complementare con bias del gyro). C puro, senza HAL.
 *
 * Convenzioni: corpo x avanti, y sinistra, z su. Mondo x nord magnetico, y ovest, z su.
 * Lo yaw e' l'angolo dal nord magnetico, positivo in senso antiorario, in (-pi, pi].
 *
 * Attenzione: Robokit_Mag_ComputeHeadingDeg e' orario e in [0, 360). Con lo stesso
 * montaggio del sensore, i due heading hanno segno opposto.
 *
 * Non compilare con -ffast-math: eliminerebbe i controlli su NaN e infinito.
 */
#ifndef SENSOR_FUSION_H
#define SENSOR_FUSION_H

#include <stdint.h>

#define SF_DT_S 0.02f /* passo fisso del filtro [s] */

#define SF_CAL_MIN_SAMPLES   50u    /* campioni minimi per accettare la calibrazione */
#define SF_CAL_MIN_EXCURSION 300.0f /* escursione minima (max - min) su x e y [mG] */

#define SF_FLAG_MAG_USED     0x01u
#define SF_FLAG_MAG_REJECTED 0x02u
#define SF_FLAG_RATE_ODO     0x04u /* rotazione presa dall'odometria */
#define SF_FLAG_INCOHERENT   0x08u /* gyro e odometria in disaccordo */
#define SF_FLAG_NO_RATE      0x10u /* ne' gyro ne' odometria */

typedef struct {
  float kp, ki, k_still, still_max_rad_s, wheel_diam_m, track_m,
        mag_min_mg, mag_max_mg, incoh_rad_s;
  uint8_t incoh_steps;
} SfConfig;

typedef struct { float off[3]; float scale[3]; } SfMagCal; /* mG, adimensionale */

/**
 * @brief Ingressi di un passo del filtro. Tutto e' nel riferimento del corpo
 *        (x avanti, y sinistra, z su): chi chiama rimappa gli assi del sensore.
 *
 * - gz_rad_s: positivo in senso antiorario visto dall'alto.
 * - ax_g, ay_g: accelerometro; in piano e fermo vale +1 g su z. Col muso in giu' ax < 0.
 * - mag_mg: campo grezzo [mG], la calibrazione la applica sf_step.
 * - rpm_l, rpm_r: positivi quando la ruota spinge il rover in avanti, su entrambi i lati.
 * Un ingresso non finito (NaN, infinito) e' trattato come sensore non valido.
 */
typedef struct {
  float gz_rad_s; uint8_t gyro_ok;
  float ax_g, ay_g; uint8_t acc_ok;
  float mag_mg[3]; uint8_t mag_ok;
  float rpm_l, rpm_r; uint8_t odo_ok;
} SfInput;

/**
 * @brief Stato del filtro.
 *
 * Equazioni, a ogni passo con il magnetometro valido (dt = SF_DT_S):
 *   e    = wrap(psi_m - yaw)       psi_m = heading dal magnetometro
 *   yaw += kp * e * dt
 *   bias -= ki * e * dt
 * Con ki = kp^2 / 4 la risposta e' a smorzamento critico (nessun rimbalzo);
 * la costante di tempo e' circa tau = 2 / kp.
 * Unita': kp [1/s], ki [1/s^2], k_still [1/s].
 * Il bias stimato del gyro e' il campo pubblico bias [rad/s].
 */
typedef struct {
  SfConfig cfg;
  SfMagCal cal;
  float yaw, bias, rate;
  uint8_t initialized, incoh_count, flags;
} SfState;

/** @brief Valori di default: kp 0.5, ki 0.0625, k_still 0.5, still_max 0.05,
 *         ruota 0.065 m, carreggiata 0.14 m, campo 200..700 mG, incoh 0.3 rad/s per 15 passi. */
void sf_default_config(SfConfig *c);

/** @brief Azzera lo stato. cfg NULL = default; cal NULL = offset 0 e scala 1. */
void sf_init(SfState *s, const SfConfig *cfg, const SfMagCal *cal);

/** @brief Un passo del filtro (SF_DT_S). Azzera i flag, integra la rotazione, stima il bias da fermo e corregge con il magnetometro. */
void sf_step(SfState *s, const SfInput *in);

/** @brief Applica la calibrazione: out = (in - off) * scale, per asse [mG]. */
void sf_apply_cal(const SfMagCal *cal, const float in_mg[3], float out_mg[3]);

/** @brief Minimo e massimo per asse dei campioni grezzi, raccolti durante un giro completo in piano. */
typedef struct { float min[3], max[3]; uint16_t n; } SfMagCalCollector;

/** @brief Azzera il collettore. */
void sf_cal_start(SfMagCalCollector *c);

/** @brief Aggiunge un campione grezzo [mG]. Ignora campioni con una componente non finita e la lettura fallita (0, 0, 0). n satura a 65535. */
void sf_cal_add(SfMagCalCollector *c, const float mag_mg[3]);

/**
 * @brief Calcola offset e scala hard-iron (solo x e y; z: offset 0, scala 1).
 *        Ritorna 1 se n >= SF_CAL_MIN_SAMPLES e l'escursione di x e y e' >= SF_CAL_MIN_EXCURSION,
 *        altrimenti 0 e *out non cambia.
 *
 *        Perche' z resta a 0: in un giro in piano z non cambia, quindi (max + min) / 2
 *        sarebbe la componente verticale B_v del campo vero, non un errore del sensore.
 */
int sf_cal_finish(const SfMagCalCollector *c, SfMagCal *out);

/**
 * @brief Heading dal nord magnetico [rad, (-pi, pi]] da campo calibrato e accelerometro.
 *        Con acc_ok = 0 non compensa l'inclinazione (roll = pitch = 0).
 *
 *        Orientamento: R = Rz(psi) * Ry(theta) * Rx(phi), cioe' prima il rollio phi attorno
 *        a x, poi il beccheggio theta attorno a y, poi lo yaw psi attorno a z.
 *        theta > 0 = muso in giu' (ax = -sin theta); phi > 0 = lato sinistro in su'
 *        (ay = sin phi * cos theta).
 *        Il campo nel piano orizzontale e' h = Ry(theta) * Rx(phi) * m; poi yaw = atan2(-h_y, h_x).
 */
float sf_mag_heading(const float m[3], float ax_g, float ay_g, uint8_t acc_ok);

/** @brief Riporta un angolo in (-pi, pi]. */
float sf_wrap_pi(float a);

/** @brief Yaw in centesimi di grado, -18000..18000, arrotondato. */
int16_t sf_yaw_cdeg(const SfState *s);

/** @brief Velocita' di rotazione in mrad/s, arrotondata e saturata a int16. */
int16_t sf_yaw_rate_mrad_s(const SfState *s);

#endif /* SENSOR_FUSION_H */
