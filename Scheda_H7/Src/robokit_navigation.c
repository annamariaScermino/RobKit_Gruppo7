/**
  ******************************************************************************
  * @file    robokit_navigation.c
  * @brief   Orchestrazione navigazione H7: MotionEC + Odometria Midpoint +
  *          Heading PID + Modello Uniciclo verso CAN 0x030.
  ******************************************************************************
  */

#include "robokit_navigation.h"
#include "fsm_logic.h"
#include "robokit_sensors_test.h"
#include <math.h>
#include <stddef.h>
#include <string.h>

#ifdef STM32H725xx
#include "FreeRTOS.h"
#include "task.h"
#define NAV_ENTER_CRIT()  taskENTER_CRITICAL()
#define NAV_EXIT_CRIT()   taskEXIT_CRITICAL()
#else
#define NAV_ENTER_CRIT()  do { } while (0)
#define NAV_EXIT_CRIT()   do { } while (0)
#endif

#define NAV_RAD_TO_DEG  (180.0f / ROVER_PI)
#define NAV_DEG_TO_RAD  (ROVER_PI / 180.0f)

volatile H7NavState g_h7_nav;

/* Stati statici (zero allocazione sullo stack del task FreeRTOS) */
static RoverKinematicsConfig  s_kin_cfg;
static Robokit_MotionEC_State s_mec;
static OdometryState          s_odom;
static HeadingCtrlState       s_hctrl;
static CanMotorCmd            s_motor_cmd;
static uint32_t               s_last_ms;
static uint8_t                s_has_ts;
static float                  s_nom_dt_s = 0.02f;

static float joystick_to_norm(int8_t axis_pct)
{
  int32_t a = (int32_t)axis_pct;
  int32_t abs_a = (a < 0) ? -a : a;
  float scaled;

  if (abs_a <= NAV_JOYSTICK_DEADBAND_PCT)
  {
    return 0.0f;
  }
  if (abs_a > 100)
  {
    abs_a = 100;
  }
  scaled = (float)(abs_a - NAV_JOYSTICK_DEADBAND_PCT) / (float)(100 - NAV_JOYSTICK_DEADBAND_PCT);
  return (a < 0) ? -scaled : scaled;
}

void Robokit_Nav_Init(float freq_hz)
{
  float f = (isfinite(freq_hz) && (freq_hz > 0.0f)) ? freq_hz : (1000.0f / (float)NAV_PERIOD_MS);
  OdometryConfig odom_cfg;
  HeadingPidConfig pid_cfg;

  s_nom_dt_s = 1.0f / f;
  s_last_ms  = 0u;
  s_has_ts   = 0u;

  Kinematics_DefaultConfig(&s_kin_cfg);
  Robokit_MotionEC_Init(&s_mec, f);

  Odometry_DefaultConfig(&odom_cfg);
  odom_cfg.track_width_m = s_kin_cfg.track_width_m;
  Odometry_Init(&s_odom, &odom_cfg);

  HeadingPid_DefaultConfig(&pid_cfg);
  HeadingCtrl_Init(&s_hctrl, &pid_cfg, HEADING_MODE_HOLD);

  NAV_ENTER_CRIT();
  memset(&s_motor_cmd, 0, sizeof(s_motor_cmd));
  memset((void *)&g_h7_nav, 0, sizeof(g_h7_nav));
  g_h7_nav.initialized      = 1u;
  g_h7_nav.ec_ready         = s_mec.initialized;
  g_h7_nav.heading_mode     = (uint8_t)s_hctrl.mode;
  g_h7_nav.cmd_heading_mode = (uint8_t)s_hctrl.mode;
  memcpy((void *)g_h7_nav.ec_lib_version, s_mec.lib_version, sizeof(s_mec.lib_version));
  NAV_EXIT_CRIT();
}

void Robokit_Nav_Step(uint32_t now_ms)
{
  /* Snapshot atomici da sensori e CAN */
  Robokit_ImuBody_t imu_body;
  Robokit_MagAxesF_t mag_cal_uT;
  uint8_t snsr_init_done, imu_ready, tilt_valid, mag_valid, alarm_flags;
  CanMotorStatus motor_last;
  CanRemoteCmd remote_last;
  uint32_t motor_rx_ok, remote_rx_ok;

  /* Variabili locali del passo */
  float dt_s;
  float acc_body_g[3];
  float mag_body_uT[3];
  uint8_t ec_ok;
  float v_l_meas_mps, v_r_meas_mps;
  float v_cmd_mps = 0.0f, w_cmd_rad_s = 0.0f, w_corr_rad_s = 0.0f;
  float v_l_ref_mps = 0.0f, v_r_ref_mps = 0.0f;
  int16_t v_sx_imp = 0, v_dx_imp = 0;
  uint8_t wheels_sat = 0u;
  uint8_t enable = 0u;
  float w_meas_for_d;
  uint8_t use_w_for_d;

  /* Lettura comandi Live Watch */
  uint8_t cmd_reset, cmd_mode, cmd_apply_tgt, cmd_test_en;
  float cmd_tgt_deg, cmd_test_v, cmd_test_w;

  if (g_h7_nav.initialized == 0u)
  {
    return;
  }

  /* 1. Calcolo dt */
  if (s_has_ts == 0u)
  {
    dt_s = s_nom_dt_s;
    s_has_ts = 1u;
  }
  else
  {
    uint32_t dt_ms = (uint32_t)(now_ms - s_last_ms);
    dt_s = (dt_ms > 0u) ? ((float)dt_ms * 0.001f) : s_nom_dt_s;
  }
  s_last_ms = now_ms;

  /* 2. Snapshot atomici */
  NAV_ENTER_CRIT();
  imu_body       = g_h7_sensors.imu_body;
  mag_cal_uT     = g_h7_sensors.mag_cal_uT;
  snsr_init_done = g_h7_sensors.init_done;
  imu_ready      = g_h7_sensors.imu_ready;
  tilt_valid     = g_h7_sensors.tilt_valid;
  mag_valid      = g_h7_sensors.mag_valid;
  alarm_flags    = g_h7_sensors.alarm_flags;

  motor_last     = g_h7_stats.motor_last;
  motor_rx_ok    = g_h7_stats.motor_st.rx_ok;
  remote_last    = g_h7_stats.remote_last;
  remote_rx_ok   = g_h7_stats.remote.rx_ok;

  cmd_reset      = g_h7_nav.cmd_reset_odom;
  cmd_mode       = g_h7_nav.cmd_heading_mode;
  cmd_apply_tgt  = g_h7_nav.cmd_apply_target;
  cmd_tgt_deg    = g_h7_nav.cmd_target_yaw_deg;
  cmd_test_en    = g_h7_nav.cmd_test_enable;
  cmd_test_v     = g_h7_nav.cmd_test_v_mps;
  cmd_test_w     = g_h7_nav.cmd_test_w_rad_s;
  g_h7_nav.cmd_reset_odom   = 0u;
  g_h7_nav.cmd_apply_target = 0u;
  NAV_EXIT_CRIT();

  /* Comandi Live Watch */
  if (cmd_reset != 0u)
  {
    Odometry_ResetPose(&s_odom, 0.0f, 0.0f, 0.0f);
    HeadingPid_Reset(&s_hctrl.pid);
    s_hctrl.hold_locked = 0u;
  }
  if (cmd_apply_tgt != 0u)
  {
    HeadingCtrl_SetTargetYaw(&s_hctrl, cmd_tgt_deg * NAV_DEG_TO_RAD);
    cmd_mode = (uint8_t)HEADING_MODE_TARGET;
  }
  else if (cmd_mode <= (uint8_t)HEADING_MODE_TARGET)
  {
    HeadingCtrl_SetMode(&s_hctrl, (HeadingCtrlMode)cmd_mode);
  }

  /* 3. Sensor Fusion MotionEC (accelerometro + magnetometro calibrato nel frame corpo) */
  acc_body_g[0] = imu_body.ax_g;
  acc_body_g[1] = imu_body.ay_g;
  acc_body_g[2] = imu_body.az_g;

  mag_body_uT[0] = ROBOKIT_MAG_BODY_X(mag_cal_uT.x, mag_cal_uT.y, mag_cal_uT.z);
  mag_body_uT[1] = ROBOKIT_MAG_BODY_Y(mag_cal_uT.x, mag_cal_uT.y, mag_cal_uT.z);
  mag_body_uT[2] = ROBOKIT_MAG_BODY_Z(mag_cal_uT.x, mag_cal_uT.y, mag_cal_uT.z);

  ec_ok = Robokit_MotionEC_Update(&s_mec,
                                  acc_body_g,
                                  mag_body_uT,
                                  dt_s,
                                  (uint8_t)((snsr_init_done != 0u) && (tilt_valid != 0u)),
                                  (uint8_t)((snsr_init_done != 0u) && (mag_valid != 0u)));

  /* 4. Odometria Midpoint (x, y, theta) fusa con MotionEC */
  if (motor_rx_ok > 0u)
  {
    v_l_meas_mps = Kinematics_TicksPerSecToMps(&s_kin_cfg, (float)motor_last.vel_sx);
    v_r_meas_mps = Kinematics_TicksPerSecToMps(&s_kin_cfg, (float)motor_last.vel_dx);
  }
  else
  {
    v_l_meas_mps = 0.0f;
    v_r_meas_mps = 0.0f;
  }

  (void)Odometry_Update(&s_odom, v_l_meas_mps, v_r_meas_mps, dt_s, s_mec.yaw_rad, ec_ok);

  /* 5. Determinazione comando (v_cmd, w_cmd) e abilitazione */
  if ((alarm_flags & H7_SNSR_ALARM_TILT_STOP) != 0u)
  {
    /* Sicurezza antiribaltamento */
    enable      = 0u;
    v_cmd_mps   = 0.0f;
    w_cmd_rad_s = 0.0f;
  }
  else if (cmd_test_en != 0u)
  {
    enable      = 1u;
    v_cmd_mps   = cmd_test_v;
    w_cmd_rad_s = cmd_test_w;
  }
#if NAV_USE_REMOTE_CMD
  else if ((remote_rx_ok > 0u) && ((remote_last.flag & CAN_REM_FLAG_LINK_OK) != 0u) &&
           ((remote_last.mode & (CAN_REM_MODE_ESTOP | CAN_REM_MODE_AUTOPILOT)) == 0u))
  {
    /* Radiocomando (src/controller dell'ESP32), joystick montati ruotati:
     * J2 asse X = velocità (> 0 avanti), J1 asse Y = sterzo (> 0 sinistra).
     * In E-STOP o AUTOPILOT il joystick non guida (ci pensa il supervisore). */
    float v_max = Kinematics_MaxLinearVelMps(&s_kin_cfg);
    float w_max = Kinematics_MaxAngularVelRadS(&s_kin_cfg);
    enable      = 1u;
    v_cmd_mps   = joystick_to_norm(remote_last.j2_x) * v_max;
    /* j1_y > 0 = sinistra -> w > 0 (antiorario), convenzione CCW positiva */
    w_cmd_rad_s = joystick_to_norm(remote_last.j1_y) * w_max;
  }
#endif
  else
  {
    enable      = 0u;
    v_cmd_mps   = 0.0f;
    w_cmd_rad_s = 0.0f;
  }

  /* 6. Ciclo Heading PID per compensazione drift */
  if (imu_ready != 0u)
  {
    w_meas_for_d = imu_body.gz_rad_s;
    use_w_for_d  = 1u;
  }
  else
  {
    w_meas_for_d = s_odom.w_rad_s;
    use_w_for_d  = 1u;
  }

  if (enable != 0u)
  {
    w_corr_rad_s = HeadingCtrl_Step(&s_hctrl,
                                    v_cmd_mps,
                                    w_cmd_rad_s,
                                    s_odom.theta_rad,
                                    w_meas_for_d,
                                    use_w_for_d,
                                    dt_s);

    /* 7. Modello uniciclo (v, w_corr) -> (v_L, v_R) -> (v_sx, v_dx) [imp/s] */
    Kinematics_UnicycleToWheels(&s_kin_cfg, v_cmd_mps, w_corr_rad_s, &v_l_ref_mps, &v_r_ref_mps);
    wheels_sat = Kinematics_UnicycleToWheelTicks(&s_kin_cfg, v_cmd_mps, w_corr_rad_s, &v_sx_imp, &v_dx_imp);
  }
  else
  {
    HeadingPid_Reset(&s_hctrl.pid);
    s_hctrl.hold_locked = 0u;
    w_corr_rad_s = 0.0f;
    v_l_ref_mps  = 0.0f;
    v_r_ref_mps  = 0.0f;
    v_sx_imp     = 0;
    v_dx_imp     = 0;
    wheels_sat   = 0u;
  }

  /* 8. Pubblicazione atomica verso CAN 0x030 e Live Watch */
  NAV_ENTER_CRIT();
  s_motor_cmd.v_sx = v_sx_imp;
  s_motor_cmd.v_dx = v_dx_imp;
  s_motor_cmd.flag = (enable != 0u) ? CAN_CMD_FLAG_ENABLE : 0u;

  g_h7_nav.step_count++;
  g_h7_nav.last_dt_s           = dt_s;
  g_h7_nav.x_m                 = s_odom.x_m;
  g_h7_nav.y_m                 = s_odom.y_m;
  g_h7_nav.theta_rad           = s_odom.theta_rad;
  g_h7_nav.theta_deg           = s_odom.theta_rad * NAV_RAD_TO_DEG;
  g_h7_nav.theta_odom_deg      = s_odom.theta_odom_rad * NAV_RAD_TO_DEG;
  g_h7_nav.total_dist_m        = s_odom.total_dist_m;
  g_h7_nav.v_meas_mps          = s_odom.v_mps;
  g_h7_nav.w_meas_rad_s        = s_odom.w_rad_s;
  g_h7_nav.ec_fused_active     = s_odom.ec_fused_active;

  g_h7_nav.ec_valid            = s_mec.valid;
  g_h7_nav.ec_heading_deg      = s_mec.heading_deg;
  g_h7_nav.ec_yaw_rad          = s_mec.yaw_rad;
  g_h7_nav.ec_pitch_deg        = s_mec.euler_deg[1];
  g_h7_nav.ec_roll_deg         = s_mec.euler_deg[2];

  g_h7_nav.heading_mode        = (uint8_t)s_hctrl.mode;
  g_h7_nav.cmd_heading_mode    = (uint8_t)s_hctrl.mode;
  g_h7_nav.heading_hold_active = s_hctrl.hold_locked;
  g_h7_nav.theta_ref_rad       = s_hctrl.theta_ref_rad;
  g_h7_nav.heading_err_deg     = s_hctrl.pid.last_err_rad * NAV_RAD_TO_DEG;
  g_h7_nav.w_pid_out_rad_s     = s_hctrl.pid.last_out_rad_s;

  g_h7_nav.v_cmd_mps           = v_cmd_mps;
  g_h7_nav.w_cmd_rad_s         = w_cmd_rad_s;
  g_h7_nav.w_corr_rad_s        = w_corr_rad_s;
  g_h7_nav.v_l_ref_mps         = v_l_ref_mps;
  g_h7_nav.v_r_ref_mps         = v_r_ref_mps;
  g_h7_nav.v_sx_ref_imp_s      = v_sx_imp;
  g_h7_nav.v_dx_ref_imp_s      = v_dx_imp;
  g_h7_nav.v_l_meas_mps        = v_l_meas_mps;
  g_h7_nav.v_r_meas_mps        = v_r_meas_mps;
  g_h7_nav.wheels_saturated    = wheels_sat;
  g_h7_nav.motors_enable       = enable;
  NAV_EXIT_CRIT();
}

void Robokit_Nav_GetMotorCmd(CanMotorCmd *out)
{
  if (out == NULL)
  {
    return;
  }
  NAV_ENTER_CRIT();
  out->v_sx = s_motor_cmd.v_sx;
  out->v_dx = s_motor_cmd.v_dx;
  out->flag = s_motor_cmd.flag;
  NAV_EXIT_CRIT();
}

void Robokit_Nav_SetCmd(float v_mps, float w_rad_s, uint8_t enable)
{
  NAV_ENTER_CRIT();
  g_h7_nav.cmd_test_v_mps  = v_mps;
  g_h7_nav.cmd_test_w_rad_s = w_rad_s;
  g_h7_nav.cmd_test_enable = (enable != 0u) ? 1u : 0u;
  NAV_EXIT_CRIT();
}

void Robokit_Nav_SetTargetYaw(float target_yaw_rad)
{
  NAV_ENTER_CRIT();
  g_h7_nav.cmd_target_yaw_deg = Odometry_WrapPi(target_yaw_rad) * NAV_RAD_TO_DEG;
  g_h7_nav.cmd_apply_target   = 1u;
  NAV_EXIT_CRIT();
}
