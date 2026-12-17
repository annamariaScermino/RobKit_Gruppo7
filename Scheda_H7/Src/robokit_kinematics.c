/**
  ******************************************************************************
  * @file    robokit_kinematics.c
  * @brief   Cinematica differenziale (modello uniciclo) in C99 puro.
  ******************************************************************************
  */

#include "robokit_kinematics.h"
#include <math.h>
#include <stddef.h>

static uint8_t cfg_valid(const RoverKinematicsConfig *cfg)
{
  if (cfg == NULL)
  {
    return 0u;
  }
  if (!isfinite(cfg->wheel_radius_m) || (cfg->wheel_radius_m <= 0.0f))
  {
    return 0u;
  }
  if (!isfinite(cfg->track_width_m) || (cfg->track_width_m <= 0.0f))
  {
    return 0u;
  }
  if (!isfinite(cfg->ticks_per_rev) || (cfg->ticks_per_rev <= 0.0f))
  {
    return 0u;
  }
  if (!isfinite(cfg->max_wheel_imp_s) || (cfg->max_wheel_imp_s <= 0.0f))
  {
    return 0u;
  }
  return 1u;
}

static int16_t round_to_i16(float x)
{
  if (!isfinite(x))
  {
    return 0;
  }
  x += (x >= 0.0f) ? 0.5f : -0.5f;
  if (x > 32767.0f)
  {
    return 32767;
  }
  if (x < -32768.0f)
  {
    return -32768;
  }
  return (int16_t)x;
}

void Kinematics_DefaultConfig(RoverKinematicsConfig *cfg)
{
  if (cfg == NULL)
  {
    return;
  }
  cfg->wheel_radius_m  = ROVER_WHEEL_RADIUS_M;
  cfg->track_width_m   = ROVER_TRACK_WIDTH_M;
  cfg->ticks_per_rev   = ROVER_ENC_TICKS_PER_REV;
  cfg->max_wheel_imp_s = ROVER_MAX_VEL_IMP_S;
}

float Kinematics_MpsToTicksPerSec(const RoverKinematicsConfig *cfg, float v_mps)
{
  float wheel_circ_m;

  if ((cfg_valid(cfg) == 0u) || !isfinite(v_mps))
  {
    return 0.0f;
  }
  wheel_circ_m = 2.0f * ROVER_PI * cfg->wheel_radius_m;
  return (v_mps / wheel_circ_m) * cfg->ticks_per_rev;
}

float Kinematics_TicksPerSecToMps(const RoverKinematicsConfig *cfg, float imp_s)
{
  float wheel_circ_m;

  if ((cfg_valid(cfg) == 0u) || !isfinite(imp_s))
  {
    return 0.0f;
  }
  wheel_circ_m = 2.0f * ROVER_PI * cfg->wheel_radius_m;
  return (imp_s / cfg->ticks_per_rev) * wheel_circ_m;
}

float Kinematics_MaxLinearVelMps(const RoverKinematicsConfig *cfg)
{
  if (cfg_valid(cfg) == 0u)
  {
    return 0.0f;
  }
  return Kinematics_TicksPerSecToMps(cfg, cfg->max_wheel_imp_s);
}

float Kinematics_MaxAngularVelRadS(const RoverKinematicsConfig *cfg)
{
  float v_max;

  if (cfg_valid(cfg) == 0u)
  {
    return 0.0f;
  }
  v_max = Kinematics_MaxLinearVelMps(cfg);
  return (2.0f * v_max) / cfg->track_width_m;
}

void Kinematics_UnicycleToWheels(const RoverKinematicsConfig *cfg,
                                 float v_mps, float w_rad_s,
                                 float *v_l_mps, float *v_r_mps)
{
  float half_w_l;

  if ((v_l_mps == NULL) || (v_r_mps == NULL))
  {
    return;
  }
  if ((cfg_valid(cfg) == 0u) || !isfinite(v_mps) || !isfinite(w_rad_s))
  {
    *v_l_mps = 0.0f;
    *v_r_mps = 0.0f;
    return;
  }

  half_w_l = 0.5f * w_rad_s * cfg->track_width_m;
  *v_l_mps = v_mps - half_w_l;
  *v_r_mps = v_mps + half_w_l;
}

uint8_t Kinematics_UnicycleToWheelTicks(const RoverKinematicsConfig *cfg,
                                        float v_mps, float w_rad_s,
                                        int16_t *v_sx_imp_s, int16_t *v_dx_imp_s)
{
  float v_l_mps = 0.0f;
  float v_r_mps = 0.0f;
  float imp_l;
  float imp_r;
  float max_abs;
  uint8_t saturated = 0u;

  if ((v_sx_imp_s == NULL) || (v_dx_imp_s == NULL))
  {
    return 0u;
  }
  if ((cfg_valid(cfg) == 0u) || !isfinite(v_mps) || !isfinite(w_rad_s))
  {
    *v_sx_imp_s = 0;
    *v_dx_imp_s = 0;
    return 0u;
  }

  Kinematics_UnicycleToWheels(cfg, v_mps, w_rad_s, &v_l_mps, &v_r_mps);
  imp_l = Kinematics_MpsToTicksPerSec(cfg, v_l_mps);
  imp_r = Kinematics_MpsToTicksPerSec(cfg, v_r_mps);

  max_abs = (fabsf(imp_l) > fabsf(imp_r)) ? fabsf(imp_l) : fabsf(imp_r);
  if (max_abs > cfg->max_wheel_imp_s)
  {
    float scale = cfg->max_wheel_imp_s / max_abs;
    imp_l *= scale;
    imp_r *= scale;
    saturated = 1u;
  }

  *v_sx_imp_s = round_to_i16(imp_l);
  *v_dx_imp_s = round_to_i16(imp_r);
  return saturated;
}

void Kinematics_WheelsToUnicycle(const RoverKinematicsConfig *cfg,
                                 float v_l_mps, float v_r_mps,
                                 float *v_mps, float *w_rad_s)
{
  if ((v_mps == NULL) || (w_rad_s == NULL))
  {
    return;
  }
  if ((cfg_valid(cfg) == 0u) || !isfinite(v_l_mps) || !isfinite(v_r_mps))
  {
    *v_mps   = 0.0f;
    *w_rad_s = 0.0f;
    return;
  }

  *v_mps   = 0.5f * (v_r_mps + v_l_mps);
  *w_rad_s = (v_r_mps - v_l_mps) / cfg->track_width_m;
}
