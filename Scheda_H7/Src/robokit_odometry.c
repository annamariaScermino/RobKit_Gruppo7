/**
  ******************************************************************************
  * @file    robokit_odometry.c
  * @brief   Odometria Midpoint (RK2) con fusione complementare MotionEC.
  ******************************************************************************
  */

#include "robokit_odometry.h"
#include <math.h>
#include <stddef.h>
#include <string.h>

float Odometry_WrapPi(float angle_rad)
{
  float wrapped;

  if (!isfinite(angle_rad))
  {
    return 0.0f;
  }
  wrapped = fmodf(angle_rad + ROVER_PI, 2.0f * ROVER_PI);
  if (wrapped <= 0.0f)
  {
    wrapped += 2.0f * ROVER_PI;
  }
  return wrapped - ROVER_PI;
}

void Odometry_DefaultConfig(OdometryConfig *cfg)
{
  if (cfg == NULL)
  {
    return;
  }
  cfg->track_width_m   = ROVER_TRACK_WIDTH_M;
  cfg->ec_fusion_alpha = ODOM_EC_FUSION_ALPHA;
  cfg->max_dt_s        = ODOM_MAX_DT_S;
}

void Odometry_Init(OdometryState *st, const OdometryConfig *cfg)
{
  if (st == NULL)
  {
    return;
  }
  memset(st, 0, sizeof(*st));
  if (cfg != NULL)
  {
    st->cfg = *cfg;
  }
  else
  {
    Odometry_DefaultConfig(&st->cfg);
  }
  if (!isfinite(st->cfg.track_width_m) || (st->cfg.track_width_m <= 0.0f))
  {
    st->cfg.track_width_m = ROVER_TRACK_WIDTH_M;
  }
  if (!isfinite(st->cfg.ec_fusion_alpha) || (st->cfg.ec_fusion_alpha < 0.0f))
  {
    st->cfg.ec_fusion_alpha = 0.0f;
  }
  else if (st->cfg.ec_fusion_alpha > 1.0f)
  {
    st->cfg.ec_fusion_alpha = 1.0f;
  }
  if (!isfinite(st->cfg.max_dt_s) || (st->cfg.max_dt_s <= 0.0f))
  {
    st->cfg.max_dt_s = ODOM_MAX_DT_S;
  }
}

void Odometry_ResetPose(OdometryState *st, float x_m, float y_m, float theta_rad)
{
  if (st == NULL)
  {
    return;
  }
  st->x_m                 = isfinite(x_m) ? x_m : 0.0f;
  st->y_m                 = isfinite(y_m) ? y_m : 0.0f;
  st->theta_rad           = Odometry_WrapPi(theta_rad);
  st->theta_odom_rad      = st->theta_rad;
  st->theta_ec_rel_rad    = st->theta_rad;
  st->theta_ec_offset_rad = 0.0f;
  st->v_mps               = 0.0f;
  st->w_rad_s             = 0.0f;
  st->total_dist_m        = 0.0f;
  st->ec_offset_latched   = 0u;
  st->ec_fused_active     = 0u;
  st->steps               = 0u;
}

uint8_t Odometry_Update(OdometryState *st,
                        float v_l_mps, float v_r_mps,
                        float dt_s,
                        float yaw_ec_rad, uint8_t ec_valid)
{
  float ds_l, ds_r, ds, dtheta_odom;
  float theta_prev, theta_pred, theta_next;
  float dtheta_eff, theta_mid;

  if (st == NULL)
  {
    return 0u;
  }
  if (!isfinite(v_l_mps) || !isfinite(v_r_mps) || !isfinite(dt_s) ||
      (dt_s <= 0.0f) || (dt_s > st->cfg.max_dt_s) ||
      (st->cfg.track_width_m <= 0.0f))
  {
    return 0u;
  }

  ds_l = v_l_mps * dt_s;
  ds_r = v_r_mps * dt_s;
  ds   = 0.5f * (ds_r + ds_l);
  dtheta_odom = (ds_r - ds_l) / st->cfg.track_width_m;

  st->v_mps         = 0.5f * (v_r_mps + v_l_mps);
  st->w_rad_s       = (v_r_mps - v_l_mps) / st->cfg.track_width_m;
  st->total_dist_m += fabsf(ds);

  theta_prev         = st->theta_rad;
  st->theta_odom_rad = Odometry_WrapPi(st->theta_odom_rad + dtheta_odom);
  theta_pred         = Odometry_WrapPi(theta_prev + dtheta_odom);

  if ((ec_valid != 0u) && isfinite(yaw_ec_rad) && (st->cfg.ec_fusion_alpha > 0.0f))
  {
    float innov;
    if (st->ec_offset_latched == 0u)
    {
      st->theta_ec_offset_rad = Odometry_WrapPi(yaw_ec_rad - theta_pred);
      st->ec_offset_latched   = 1u;
    }
    st->theta_ec_rel_rad = Odometry_WrapPi(yaw_ec_rad - st->theta_ec_offset_rad);
    innov                = Odometry_WrapPi(st->theta_ec_rel_rad - theta_pred);
    theta_next           = Odometry_WrapPi(theta_pred + st->cfg.ec_fusion_alpha * innov);
    st->ec_fused_active  = 1u;
  }
  else
  {
    theta_next          = theta_pred;
    st->ec_fused_active = 0u;
  }

  /* Integrazione Midpoint (Runge-Kutta 2° ordine) */
  dtheta_eff = Odometry_WrapPi(theta_next - theta_prev);
  theta_mid  = theta_prev + 0.5f * dtheta_eff;

  st->x_m       += ds * cosf(theta_mid);
  st->y_m       += ds * sinf(theta_mid);
  st->theta_rad  = theta_next;
  st->steps++;

  return 1u;
}
