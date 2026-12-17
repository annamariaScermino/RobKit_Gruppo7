/**
  ******************************************************************************
  * @file    robokit_heading_pid.c
  * @brief   Heading PID con anti-windup e Heading Controller (HOLD / TARGET).
  ******************************************************************************
  */

#include "robokit_heading_pid.h"
#include "robokit_odometry.h"
#include <math.h>
#include <stddef.h>
#include <string.h>

static float clamp_sym(float val, float limit)
{
  if (val > limit)
  {
    return limit;
  }
  if (val < -limit)
  {
    return -limit;
  }
  return val;
}

void HeadingPid_DefaultConfig(HeadingPidConfig *cfg)
{
  if (cfg == NULL)
  {
    return;
  }
  cfg->kp                      = HEADING_PID_KP;
  cfg->ki                      = HEADING_PID_KI;
  cfg->kd                      = HEADING_PID_KD;
  cfg->max_omega_rad_s         = HEADING_PID_MAX_OMEGA_RAD_S;
  cfg->max_integral            = HEADING_PID_MAX_INTEGRAL;
  cfg->deadband_rad            = HEADING_PID_DEADBAND_RAD;
  cfg->d_filter_tau_s          = HEADING_PID_D_FILTER_TAU_S;
  cfg->v_hold_min_mps          = HEADING_CTRL_V_HOLD_MIN_MPS;
  cfg->w_manual_deadband_rad_s = HEADING_CTRL_W_MANUAL_DB_RAD_S;
}

void HeadingPid_Init(HeadingPidState *st, const HeadingPidConfig *cfg)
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
    HeadingPid_DefaultConfig(&st->cfg);
  }
  if (!isfinite(st->cfg.max_omega_rad_s) || (st->cfg.max_omega_rad_s <= 0.0f))
  {
    st->cfg.max_omega_rad_s = HEADING_PID_MAX_OMEGA_RAD_S;
  }
  if (!isfinite(st->cfg.max_integral) || (st->cfg.max_integral < 0.0f))
  {
    st->cfg.max_integral = HEADING_PID_MAX_INTEGRAL;
  }
  if (!isfinite(st->cfg.deadband_rad) || (st->cfg.deadband_rad < 0.0f))
  {
    st->cfg.deadband_rad = 0.0f;
  }
}

void HeadingPid_Reset(HeadingPidState *st)
{
  if (st == NULL)
  {
    return;
  }
  st->integral       = 0.0f;
  st->prev_err_rad   = 0.0f;
  st->d_filtered     = 0.0f;
  st->last_err_rad   = 0.0f;
  st->last_out_rad_s = 0.0f;
  st->has_prev       = 0u;
}

float HeadingPid_Step(HeadingPidState *st,
                      float theta_ref_rad,
                      float theta_meas_rad,
                      float w_meas_rad_s,
                      uint8_t use_w_meas_for_d,
                      float dt_s)
{
  float err, err_eff;
  float p_term, d_term, i_cand, u_unsat, u_sat;
  uint8_t sat_blocks_i = 0u;

  if (st == NULL)
  {
    return 0.0f;
  }
  if (!isfinite(theta_ref_rad) || !isfinite(theta_meas_rad) ||
      !isfinite(dt_s) || (dt_s <= 0.0f))
  {
    st->last_out_rad_s = 0.0f;
    return 0.0f;
  }

  err = Odometry_WrapPi(theta_ref_rad - theta_meas_rad);
  st->last_err_rad = err;

  /* Deadband per evitare micro-oscillazioni quando il rover e' allineato */
  if (fabsf(err) <= st->cfg.deadband_rad)
  {
    err_eff = 0.0f;
  }
  else
  {
    err_eff = err;
  }

  p_term = st->cfg.kp * err_eff;

  /* Termine derivativo: preferisce -kd * w_meas (zero derivative kick) */
  if ((use_w_meas_for_d != 0u) && isfinite(w_meas_rad_s))
  {
    d_term = -st->cfg.kd * w_meas_rad_s;
  }
  else if (st->has_prev != 0u)
  {
    float raw_d = Odometry_WrapPi(err - st->prev_err_rad) / dt_s;
    float alpha_d = dt_s / (st->cfg.d_filter_tau_s + dt_s);
    st->d_filtered += alpha_d * (raw_d - st->d_filtered);
    d_term = st->cfg.kd * st->d_filtered;
  }
  else
  {
    st->d_filtered = 0.0f;
    d_term = 0.0f;
  }

  st->prev_err_rad = err;
  st->has_prev     = 1u;

  /* Calcolo integratore con anti-windup condizionale */
  i_cand = clamp_sym(st->integral + (st->cfg.ki * err_eff * dt_s), st->cfg.max_integral);
  u_unsat = p_term + i_cand + d_term;
  u_sat   = clamp_sym(u_unsat, st->cfg.max_omega_rad_s);

  if (((u_unsat > st->cfg.max_omega_rad_s) && (err_eff > 0.0f)) ||
      ((u_unsat < -st->cfg.max_omega_rad_s) && (err_eff < 0.0f)))
  {
    sat_blocks_i = 1u;
  }

  if (sat_blocks_i == 0u)
  {
    st->integral = i_cand;
  }
  else
  {
    u_sat = clamp_sym(p_term + st->integral + d_term, st->cfg.max_omega_rad_s);
  }

  st->last_out_rad_s = u_sat;
  return u_sat;
}

void HeadingCtrl_Init(HeadingCtrlState *ctrl, const HeadingPidConfig *cfg, HeadingCtrlMode mode)
{
  if (ctrl == NULL)
  {
    return;
  }
  HeadingPid_Init(&ctrl->pid, cfg);
  ctrl->mode          = mode;
  ctrl->theta_ref_rad = 0.0f;
  ctrl->hold_locked   = 0u;
}

void HeadingCtrl_SetMode(HeadingCtrlState *ctrl, HeadingCtrlMode mode)
{
  if (ctrl == NULL)
  {
    return;
  }
  if (ctrl->mode != mode)
  {
    ctrl->mode        = mode;
    ctrl->hold_locked = 0u;
    HeadingPid_Reset(&ctrl->pid);
  }
}

void HeadingCtrl_SetTargetYaw(HeadingCtrlState *ctrl, float target_yaw_rad)
{
  if (ctrl == NULL)
  {
    return;
  }
  ctrl->theta_ref_rad = Odometry_WrapPi(target_yaw_rad);
  ctrl->mode          = HEADING_MODE_TARGET;
  ctrl->hold_locked   = 1u;
  HeadingPid_Reset(&ctrl->pid);
}

float HeadingCtrl_Step(HeadingCtrlState *ctrl,
                       float v_cmd_mps,
                       float w_cmd_rad_s,
                       float theta_meas_rad,
                       float w_meas_rad_s,
                       uint8_t use_w_meas_for_d,
                       float dt_s)
{
  if (ctrl == NULL)
  {
    return isfinite(w_cmd_rad_s) ? w_cmd_rad_s : 0.0f;
  }
  if (!isfinite(v_cmd_mps))
  {
    v_cmd_mps = 0.0f;
  }
  if (!isfinite(w_cmd_rad_s))
  {
    w_cmd_rad_s = 0.0f;
  }

  if (ctrl->mode == HEADING_MODE_OFF)
  {
    ctrl->hold_locked   = 0u;
    ctrl->theta_ref_rad = Odometry_WrapPi(theta_meas_rad);
    HeadingPid_Reset(&ctrl->pid);
    return w_cmd_rad_s;
  }

  if (ctrl->mode == HEADING_MODE_TARGET)
  {
    ctrl->hold_locked = 1u;
    return HeadingPid_Step(&ctrl->pid,
                           ctrl->theta_ref_rad,
                           theta_meas_rad,
                           w_meas_rad_s,
                           use_w_meas_for_d,
                           dt_s);
  }

  /* HEADING_MODE_HOLD: compensazione drift in rettilineo, passaggio trasparente in curva */
  if (fabsf(w_cmd_rad_s) > ctrl->pid.cfg.w_manual_deadband_rad_s)
  {
    ctrl->hold_locked   = 0u;
    ctrl->theta_ref_rad = Odometry_WrapPi(theta_meas_rad);
    HeadingPid_Reset(&ctrl->pid);
    return w_cmd_rad_s;
  }

  if (fabsf(v_cmd_mps) >= ctrl->pid.cfg.v_hold_min_mps)
  {
    if (ctrl->hold_locked == 0u)
    {
      ctrl->theta_ref_rad = Odometry_WrapPi(theta_meas_rad);
      ctrl->hold_locked   = 1u;
      HeadingPid_Reset(&ctrl->pid);
    }
    return HeadingPid_Step(&ctrl->pid,
                           ctrl->theta_ref_rad,
                           theta_meas_rad,
                           w_meas_rad_s,
                           use_w_meas_for_d,
                           dt_s);
  }

  /* Fermo: reset integratore e nessuna rotazione */
  ctrl->hold_locked   = 0u;
  ctrl->theta_ref_rad = Odometry_WrapPi(theta_meas_rad);
  HeadingPid_Reset(&ctrl->pid);
  return 0.0f;
}
