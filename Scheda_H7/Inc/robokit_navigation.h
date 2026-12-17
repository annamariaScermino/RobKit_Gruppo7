/**
  ******************************************************************************
  * @file    robokit_navigation.h
  * @brief   Orchestrazione di cinematica differenziale (uniciclo), odometria
  *          Midpoint, Sensor Fusion MotionEC e Heading PID su Scheda H7.
  *
  *          Eseguito periodicamente nel task FreeRTOS OS_Task_Odomtry (50 Hz).
  *          Espone lo stato completo in Live Watch tramite g_h7_nav e fornisce
  *          il comando ruote (v_sx, v_dx, flag) a fsm_logic.c per il frame CAN 0x030.
  ******************************************************************************
  */

#ifndef ROBOKIT_NAVIGATION_H
#define ROBOKIT_NAVIGATION_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>
#include "can_comm.h"
#include "robokit_kinematics.h"
#include "robokit_motion_ec.h"
#include "robokit_odometry.h"
#include "robokit_heading_pid.h"

#ifndef NAV_PERIOD_MS
#define NAV_PERIOD_MS            20u    /**< Periodo task navigazione/odometria [ms] (50 Hz) */
#endif

#ifndef NAV_JOYSTICK_DEADBAND_PCT
#define NAV_JOYSTICK_DEADBAND_PCT 5     /**< Deadband assi joystick [-100..+100] */
#endif

#ifndef NAV_USE_REMOTE_CMD
#define NAV_USE_REMOTE_CMD       1u     /**< 1 = guida da frame CAN 0x040 quando LINK_OK */
#endif

typedef struct
{
  /* Stato esecuzione */
  uint8_t  initialized;
  uint32_t step_count;
  float    last_dt_s;

  /* Odometria Midpoint (x, y, theta) */
  float    x_m;
  float    y_m;
  float    theta_rad;
  float    theta_deg;
  float    theta_odom_deg;
  float    total_dist_m;
  float    v_meas_mps;
  float    w_meas_rad_s;
  uint8_t  ec_fused_active;

  /* Sensor Fusion MotionEC */
  uint8_t  ec_ready;
  uint8_t  ec_valid;
  float    ec_heading_deg;
  float    ec_yaw_rad;
  float    ec_roll_deg;
  float    ec_pitch_deg;
  char     ec_lib_version[ROBOKIT_MEC_VER_LEN];

  /* Heading PID */
  uint8_t  heading_mode;          /**< HeadingCtrlMode (0=OFF, 1=HOLD, 2=TARGET) */
  uint8_t  heading_hold_active;
  float    theta_ref_rad;
  float    heading_err_deg;
  float    w_pid_out_rad_s;

  /* Cinematica uniciclo e comandi ruote verso CAN 0x030 */
  float    v_cmd_mps;
  float    w_cmd_rad_s;
  float    w_corr_rad_s;
  float    v_l_ref_mps;
  float    v_r_ref_mps;
  int16_t  v_sx_ref_imp_s;
  int16_t  v_dx_ref_imp_s;
  float    v_l_meas_mps;
  float    v_r_meas_mps;
  uint8_t  wheels_saturated;
  uint8_t  motors_enable;

  /* Comandi Live Watch (debug / collaudo al banco) */
  uint8_t  cmd_reset_odom;        /**< Scrivere 1 per azzerare (x, y, theta) */
  uint8_t  cmd_heading_mode;      /**< 0=OFF, 1=HOLD, 2=TARGET */
  uint8_t  cmd_apply_target;      /**< Scrivere 1 per inseguire cmd_target_yaw_deg */
  float    cmd_target_yaw_deg;    /**< Angolo target [deg] per HEADING_MODE_TARGET */
  uint8_t  cmd_test_enable;       /**< 1 = usa cmd_test_v_mps / cmd_test_w_rad_s */
  float    cmd_test_v_mps;
  float    cmd_test_w_rad_s;
} H7NavState;

extern volatile H7NavState g_h7_nav;

/**
  * @brief  Inizializza cinematica, MotionEC, odometria Midpoint e Heading PID.
  * @param  freq_hz Frequenza di chiamata prevista [Hz] (es. 50.0f).
  */
void Robokit_Nav_Init(float freq_hz);

/**
  * @brief  Esegue un passo completo: MotionEC -> Odometria Midpoint ->
  *         Heading PID -> Modello Uniciclo -> comando ruote 0x030.
  * @param  now_ms Timestamp corrente in ms (HAL_GetTick()).
  */
void Robokit_Nav_Step(uint32_t now_ms);

/**
  * @brief  Restituisce in modo atomico l'ultimo comando ruote per il CAN 0x030.
  */
void Robokit_Nav_GetMotorCmd(CanMotorCmd *out);

/**
  * @brief  Imposta un comando esplicito di test/autonomo (v [m/s], w [rad/s]).
  */
void Robokit_Nav_SetCmd(float v_mps, float w_rad_s, uint8_t enable);

/**
  * @brief  Imposta un angolo di prua target [rad] in modalita' HEADING_MODE_TARGET.
  */
void Robokit_Nav_SetTargetYaw(float target_yaw_rad);

#ifdef __cplusplus
}
#endif

#endif /* ROBOKIT_NAVIGATION_H */
