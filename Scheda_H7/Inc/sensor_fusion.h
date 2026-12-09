/**
 * @file    sensor_fusion.h
 * @brief   Stima dello yaw (filtro complementare con bias del gyro). C puro, senza HAL.
 *
 * Convenzioni: corpo x avanti, y sinistra, z su. Mondo x nord magnetico, y ovest, z su.
 * Lo yaw e' l'angolo dal nord magnetico, positivo in senso antiorario, in (-pi, pi].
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

typedef struct {
  float gz_rad_s; uint8_t gyro_ok;
  float ax_g, ay_g; uint8_t acc_ok;
  float mag_mg[3]; uint8_t mag_ok;
  float rpm_l, rpm_r; uint8_t odo_ok;
} SfInput;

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

/** @brief Aggiunge un campione grezzo [mG]. Ignora campioni con una componente non finita. n satura a 65535. */
void sf_cal_add(SfMagCalCollector *c, const float mag_mg[3]);

/**
 * @brief Calcola offset e scala hard-iron (solo x e y; z: offset 0, scala 1).
 *        Ritorna 1 se n >= 50 e l'escursione di x e y e' >= 300 mG, altrimenti 0 e *out non cambia.
 */
int sf_cal_finish(const SfMagCalCollector *c, SfMagCal *out);

/**
 * @brief Heading dal nord magnetico [rad, (-pi, pi]] da campo calibrato e accelerometro.
 *        Con acc_ok = 0 non compensa l'inclinazione (roll = pitch = 0).
 */
float sf_mag_heading(const float m[3], float ax_g, float ay_g, uint8_t acc_ok);

/** @brief Riporta un angolo in (-pi, pi]. */
float sf_wrap_pi(float a);

/** @brief Yaw in centesimi di grado, -18000..18000, arrotondato. */
int16_t sf_yaw_cdeg(const SfState *s);

/** @brief Velocita' di rotazione in mrad/s, arrotondata e saturata a int16. */
int16_t sf_yaw_rate_mrad_s(const SfState *s);

#endif /* SENSOR_FUSION_H */
