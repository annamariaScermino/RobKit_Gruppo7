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

/** @brief Velocita' di una ruota [m/s] da giri/min. */
static float wheel_speed(const SfState *s, float rpm)
{
  return rpm * SF_PI * s->cfg.wheel_diam_m / 60.0f;
}

void sf_step(SfState *s, const SfInput *in)
{
  s->flags = 0u;
  if (in->gyro_ok) {
    s->rate = in->gz_rad_s - s->bias;
  } else if (in->odo_ok) {
    /* (v_R - v_L) / carreggiata: positivo in senso antiorario, come gz */
    s->rate = (wheel_speed(s, in->rpm_r) - wheel_speed(s, in->rpm_l)) / s->cfg.track_m;
    s->flags |= SF_FLAG_RATE_ODO;
  } else {
    s->rate = 0.0f;
    s->flags |= SF_FLAG_NO_RATE;
  }
  s->yaw = sf_wrap_pi(s->yaw + s->rate * SF_DT_S);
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
