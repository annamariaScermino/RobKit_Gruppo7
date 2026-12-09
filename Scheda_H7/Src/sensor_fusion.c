/**
 * @file    sensor_fusion.c
 * @brief   Stima dello yaw, vedi sensor_fusion.h.
 */
#include "sensor_fusion.h"
#include <math.h>
#include <string.h>

#define SF_PI 3.14159265f

void sf_default_config(SfConfig *c)
{
  c->kp = 0.5f;
  c->ki = 0.0625f;
  c->k_still = 0.5f;
  c->still_max_rad_s = 0.05f;
  c->wheel_diam_m = 0.065f;
  c->track_m = 0.14f;
  c->mag_min_mg = 200.0f;
  c->mag_max_mg = 700.0f;
  c->incoh_rad_s = 0.3f;
  c->incoh_steps = 15u;
}

void sf_init(SfState *s, const SfConfig *cfg, const SfMagCal *cal)
{
  int i;
  memset(s, 0, sizeof *s);
  if (cfg != NULL) {
    s->cfg = *cfg;
  } else {
    sf_default_config(&s->cfg);
  }
  if (cal != NULL) {
    s->cal = *cal;
  } else {
    for (i = 0; i < 3; i++) {
      s->cal.off[i] = 0.0f;
      s->cal.scale[i] = 1.0f;
    }
  }
}

float sf_wrap_pi(float a)
{
  a = fmodf(a, 2.0f * SF_PI);
  if (a > SF_PI) a -= 2.0f * SF_PI;
  if (a <= -SF_PI) a += 2.0f * SF_PI;
  return a;
}

void sf_apply_cal(const SfMagCal *cal, const float in_mg[3], float out_mg[3])
{
  int i;
  for (i = 0; i < 3; i++) {
    out_mg[i] = (in_mg[i] - cal->off[i]) * cal->scale[i];
  }
}

/** @brief Limita x a [-1, 1]; un NaN diventa -1, cosi' asinf non riceve mai NaN. */
static float clamp_unit(float x)
{
  if (!(x > -1.0f)) x = -1.0f;
  if (x > 1.0f) x = 1.0f;
  return x;
}

float sf_mag_heading(const float m[3], float ax_g, float ay_g, uint8_t acc_ok)
{
  float theta = 0.0f, phi = 0.0f;
  float mx_h, my_h;
  if (acc_ok) {
    /* da fermo: ax = -sin(theta), ay = sin(phi) * cos(theta) */
    float c;
    theta = asinf(clamp_unit(-ax_g));
    c = cosf(theta);
    if (c < 1e-6f) c = 1e-6f; /* theta = +-90 gradi: evita la divisione per zero */
    phi = asinf(clamp_unit(ay_g / c));
  }
  /* campo riportato nel piano orizzontale; nord = +x, quindi yaw = atan2(-my_h, mx_h) */
  mx_h = m[0] * cosf(theta) + (m[1] * sinf(phi) + m[2] * cosf(phi)) * sinf(theta);
  my_h = m[1] * cosf(phi) - m[2] * sinf(phi);
  return atan2f(-my_h, mx_h);
}

/** @brief Velocita' di una ruota [m/s] da giri/min. */
static float wheel_speed(const SfState *s, float rpm)
{
  return rpm * SF_PI * s->cfg.wheel_diam_m / 60.0f;
}

/** @brief Rotazione da odometria [rad/s]: (v_R - v_L) / carreggiata, positiva in senso antiorario come gz. */
static float odo_rate(const SfState *s, const SfInput *in)
{
  return (wheel_speed(s, in->rpm_r) - wheel_speed(s, in->rpm_l)) / s->cfg.track_m;
}

void sf_step(SfState *s, const SfInput *in)
{
  const float old_bias = s->bias;
  /* un ingresso non finito vale come sensore non valido: un solo NaN nello stato lo avvelenerebbe per sempre */
  const uint8_t gyro_ok = (uint8_t)(in->gyro_ok && isfinite(in->gz_rad_s));
  const uint8_t odo_ok = (uint8_t)(in->odo_ok && isfinite(in->rpm_l) && isfinite(in->rpm_r));
  const uint8_t acc_ok = (uint8_t)(in->acc_ok && isfinite(in->ax_g) && isfinite(in->ay_g));
  s->flags = 0u;
  if (gyro_ok) {
    s->rate = in->gz_rad_s - s->bias;
  } else if (odo_ok) {
    s->rate = odo_rate(s, in);
    s->flags |= SF_FLAG_RATE_ODO;
  } else {
    s->rate = 0.0f;
    s->flags |= SF_FLAG_NO_RATE;
  }
  s->yaw = sf_wrap_pi(s->yaw + s->rate * SF_DT_S);

  /* Coerenza: gyro (con il bias di prima di questo passo) contro odometria. Non tocca lo yaw. */
  if (gyro_ok && odo_ok) {
    if (fabsf((in->gz_rad_s - old_bias) - odo_rate(s, in)) > s->cfg.incoh_rad_s) {
      if (s->incoh_count < 255u) s->incoh_count++;
    } else {
      s->incoh_count = 0u;
    }
  } else {
    s->incoh_count = 0u;
  }
  if (s->incoh_count >= s->cfg.incoh_steps) s->flags |= SF_FLAG_INCOHERENT;

  /* Rover fermo (encoder a zero): il gyro misura solo il suo bias. La soglia evita di
   * imparare come bias una rotazione vera con gli encoder fermi (guasto encoder). */
  if (gyro_ok && odo_ok && in->rpm_l == 0.0f && in->rpm_r == 0.0f &&
      fabsf(in->gz_rad_s - s->bias) < s->cfg.still_max_rad_s) {
    s->bias += s->cfg.k_still * (in->gz_rad_s - s->bias) * SF_DT_S;
  }

  if (in->mag_ok) {
    float m[3], n, psi_m, e;
    sf_apply_cal(&s->cal, in->mag_mg, m);
    n = sqrtf(m[0] * m[0] + m[1] * m[1] + m[2] * m[2]);
    /* scritto cosi' un n NaN viene scartato */
    if (n >= s->cfg.mag_min_mg && n <= s->cfg.mag_max_mg) {
      psi_m = sf_mag_heading(m, in->ax_g, in->ay_g, acc_ok);
      if (!s->initialized) {
        s->yaw = sf_wrap_pi(psi_m);
        s->initialized = 1u;
      } else {
        e = sf_wrap_pi(psi_m - s->yaw);
        s->yaw = sf_wrap_pi(s->yaw + s->cfg.kp * e * SF_DT_S);
        if (gyro_ok) s->bias -= s->cfg.ki * e * SF_DT_S;
      }
      s->flags |= SF_FLAG_MAG_USED;
    } else {
      s->flags |= SF_FLAG_MAG_REJECTED;
    }
  }
}

int16_t sf_yaw_cdeg(const SfState *s)
{
  float v = roundf(s->yaw * (18000.0f / SF_PI));
  if (v > 18000.0f) v = 18000.0f;
  if (v < -18000.0f) v = -18000.0f;
  return (int16_t)v;
}

int16_t sf_yaw_rate_mrad_s(const SfState *s)
{
  float v = roundf(s->rate * 1000.0f);
  if (v > 32767.0f) v = 32767.0f;
  if (v < -32768.0f) v = -32768.0f;
  return (int16_t)v;
}

void sf_cal_start(SfMagCalCollector *c)
{
  int i;
  for (i = 0; i < 3; i++) {
    c->min[i] = INFINITY;
    c->max[i] = -INFINITY;
  }
  c->n = 0u;
}

void sf_cal_add(SfMagCalCollector *c, const float mag_mg[3])
{
  int i;
  for (i = 0; i < 3; i++) {
    if (!isfinite(mag_mg[i])) return;
  }
  /* (0, 0, 0) esatti = lettura fallita del sensore: non e' un campo vero e falserebbe min e max */
  if (mag_mg[0] == 0.0f && mag_mg[1] == 0.0f && mag_mg[2] == 0.0f) return;
  for (i = 0; i < 3; i++) {
    if (mag_mg[i] < c->min[i]) c->min[i] = mag_mg[i];
    if (mag_mg[i] > c->max[i]) c->max[i] = mag_mg[i];
  }
  if (c->n < UINT16_MAX) c->n++;
}

int sf_cal_finish(const SfMagCalCollector *c, SfMagCal *out)
{
  float rx, ry;
  if (c->n < SF_CAL_MIN_SAMPLES) return 0;
  if (!((c->max[0] - c->min[0]) >= SF_CAL_MIN_EXCURSION)) return 0;
  if (!((c->max[1] - c->min[1]) >= SF_CAL_MIN_EXCURSION)) return 0;
  rx = 0.5f * (c->max[0] - c->min[0]);
  ry = 0.5f * (c->max[1] - c->min[1]);
  /* hard-iron: il centro dell'ellisse e' l'offset; soft-iron semplificato: porta i due raggi alla media */
  /* off[2] resta 0: in un giro in piano z non cambia, (max + min) / 2 toglierebbe B_v dal campo */
  out->off[0] = 0.5f * (c->max[0] + c->min[0]);
  out->off[1] = 0.5f * (c->max[1] + c->min[1]);
  out->off[2] = 0.0f;
  out->scale[0] = 0.5f * (rx + ry) / rx;
  out->scale[1] = 0.5f * (rx + ry) / ry;
  out->scale[2] = 1.0f;
  return 1;
}
