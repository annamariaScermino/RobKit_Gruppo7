/**
 * @file    test_h7_kinematics.c
 * @brief   Test unitari sul PC per cinematica uniciclo, odometria Midpoint,
 *          wrapper MotionEC (stub analitico ENU) e Heading PID (compensazione drift).
 *
 * Compilazione (dalla radice del repo):
 *   gcc -std=c99 -Wall -Wextra -Werror -DROBOKIT_MOTION_EC_USE_STUB \
 *       -IScheda_H7/Inc \
 *       Scheda_G4/Tests/test_h7_kinematics.c \
 *       Scheda_H7/Src/robokit_kinematics.c \
 *       Scheda_H7/Src/robokit_motion_ec.c \
 *       Scheda_H7/Src/robokit_odometry.c \
 *       Scheda_H7/Src/robokit_heading_pid.c \
 *       -lm -o test_h7_kinematics
 */
#include <stdio.h>
#include <math.h>
#include <stdint.h>
#include "robokit_kinematics.h"
#include "robokit_motion_ec.h"
#include "robokit_odometry.h"
#include "robokit_heading_pid.h"

static int fails = 0;

static int nearf(float a, float b, float tol)
{
  return (fabsf(a - b) <= tol) ? 1 : 0;
}

#define CHECK(cond) do { \
  if (!(cond)) { \
    printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond); \
    fails++; \
  } \
} while (0)

static void test_kinematics(void)
{
  RoverKinematicsConfig cfg;
  float v_l = 0.0f, v_r = 0.0f;
  float v_out = 0.0f, w_out = 0.0f;
  int16_t sx = 0, dx = 0;
  uint8_t sat;

  Kinematics_DefaultConfig(&cfg);

  /* 1. Rettilineo puro */
  Kinematics_UnicycleToWheels(&cfg, 0.20f, 0.0f, &v_l, &v_r);
  CHECK(nearf(v_l, 0.20f, 1e-6f));
  CHECK(nearf(v_r, 0.20f, 1e-6f));

  /* 2. Rotazione sul posto antioraria (w > 0 => v_R > 0, v_L < 0) */
  Kinematics_UnicycleToWheels(&cfg, 0.0f, 2.0f, &v_l, &v_r);
  CHECK(nearf(v_l, -cfg.track_width_m, 1e-6f));
  CHECK(nearf(v_r,  cfg.track_width_m, 1e-6f));

  /* 3. Round-trip inversa -> diretta */
  Kinematics_UnicycleToWheels(&cfg, 0.15f, -1.2f, &v_l, &v_r);
  Kinematics_WheelsToUnicycle(&cfg, v_l, v_r, &v_out, &w_out);
  CHECK(nearf(v_out,  0.15f, 1e-5f));
  CHECK(nearf(w_out, -1.2f,  1e-5f));

  /* 4. Conversione m/s <-> imp/s e saturazione proporzionale */
  sat = Kinematics_UnicycleToWheelTicks(&cfg, 10.0f, 5.0f, &sx, &dx);
  CHECK(sat == 1u);
  CHECK(dx == (int16_t)cfg.max_wheel_imp_s);
  CHECK((sx > 0) && (sx < dx));

  /* 5. Ingressi NaN/Inf -> 0 sicuro */
  sat = Kinematics_UnicycleToWheelTicks(&cfg, NAN, 1.0f, &sx, &dx);
  CHECK((sat == 0u) && (sx == 0) && (dx == 0));
}

static void test_odometry_midpoint_and_fusion(void)
{
  OdometryConfig cfg;
  OdometryState st;
  int i;
  const float dt = 0.02f;

  Odometry_DefaultConfig(&cfg);
  Odometry_Init(&st, &cfg);

  /* 1. Rettilineo 1.0 m lungo X */
  for (i = 0; i < 100; i++)
  {
    CHECK(Odometry_Update(&st, 0.5f, 0.5f, dt, 0.0f, 0u) == 1u);
  }
  CHECK(nearf(st.x_m, 1.0f, 1e-4f));
  CHECK(nearf(st.y_m, 0.0f, 1e-4f));
  CHECK(nearf(st.theta_rad, 0.0f, 1e-4f));

  /* 2. Rotazione sul posto +90 deg (+pi/2) poi 1.0 m avanti -> (0, 1, pi/2) */
  Odometry_ResetPose(&st, 0.0f, 0.0f, 0.0f);
  {
    float w_turn = (0.5f * ROVER_PI) / 1.0f; /* 90 deg in 1 s (50 passi) */
    float v_wheel = 0.5f * w_turn * cfg.track_width_m;
    for (i = 0; i < 50; i++)
    {
      Odometry_Update(&st, -v_wheel, v_wheel, dt, 0.0f, 0u);
    }
    CHECK(nearf(st.theta_rad, 0.5f * ROVER_PI, 1e-4f));
    for (i = 0; i < 100; i++)
    {
      Odometry_Update(&st, 0.5f, 0.5f, dt, 0.0f, 0u);
    }
    CHECK(nearf(st.x_m, 0.0f, 1e-3f));
    CHECK(nearf(st.y_m, 1.0f, 1e-3f));
  }

  /* 3. Semicerchio di raggio R = 0.5 m: Midpoint arriva a (0, 1.0, pi) */
  Odometry_ResetPose(&st, 0.0f, 0.0f, 0.0f);
  {
    const float R = 0.5f;
    const float v = 0.5f * ROVER_PI * R / 2.0f; /* 2 s per mezza circonferenza? pi*R/2s */
    const float v_arc = (ROVER_PI * R) / 2.0f;
    const float w_arc = ROVER_PI / 2.0f;
    float v_l = v_arc - 0.5f * w_arc * cfg.track_width_m;
    float v_r = v_arc + 0.5f * w_arc * cfg.track_width_m;
    (void)v;
    for (i = 0; i < 100; i++)
    {
      Odometry_Update(&st, v_l, v_r, dt, 0.0f, 0u);
    }
    CHECK(nearf(st.x_m, 0.0f, 2e-3f));
    CHECK(nearf(st.y_m, 2.0f * R, 2e-3f));
    CHECK(nearf(fabsf(st.theta_rad), ROVER_PI, 1e-3f));
  }

  /* 4. Fusione MotionEC: latch offset iniziale + compensazione drift encoder */
  Odometry_ResetPose(&st, 0.0f, 0.0f, 0.0f);
  {
    const float mag_init = 2.1f; /* bussola iniziale arbitraria (~120 deg) */
    for (i = 0; i < 200; i++)
    {
      /* Ruota destra slitta +10%, ma MotionEC vede rotta vera costante = mag_init */
      Odometry_Update(&st, 0.20f, 0.22f, dt, mag_init, 1u);
    }
    /* Odometria pura deriva molto, mentre theta fuso resta vicino a 0 */
    CHECK(fabsf(st.theta_odom_rad) > 0.4f);
    CHECK(fabsf(st.theta_rad) < 0.08f);

    /* Disturbo magnetico (ec_valid == 0): nessun salto improvviso */
    {
      float th_before = st.theta_rad;
      Odometry_Update(&st, 0.20f, 0.20f, dt, -1.5f, 0u);
      CHECK(st.ec_fused_active == 0u);
      CHECK(nearf(st.theta_rad, th_before, 1e-5f));
    }
  }
}

static void test_heading_pid_and_drift_rejection(void)
{
  HeadingPidConfig cfg;
  HeadingPidState pid;
  HeadingCtrlState ctrl;
  int i;
  const float dt = 0.02f;

  HeadingPid_DefaultConfig(&cfg);
  HeadingPid_Init(&pid, &cfg);

  /* 1. Errore angolare minimo attraverso +-pi: ref=+175 deg, meas=-175 deg => err=-10 deg */
  {
    float ref  =  175.0f * ROVER_PI / 180.0f;
    float meas = -175.0f * ROVER_PI / 180.0f;
    float u = HeadingPid_Step(&pid, ref, meas, 0.0f, 1u, dt);
    CHECK(nearf(pid.last_err_rad, -10.0f * ROVER_PI / 180.0f, 1e-4f));
    CHECK(u < 0.0f);
  }

  /* 2. Deadband */
  HeadingPid_Reset(&pid);
  CHECK(nearf(HeadingPid_Step(&pid, 0.0f, 0.005f, 0.0f, 1u, dt), 0.0f, 1e-6f));

  /* 3. Anti-windup su saturazione persistente */
  HeadingPid_Reset(&pid);
  for (i = 0; i < 200; i++)
  {
    float u = HeadingPid_Step(&pid, 1.5f, 0.0f, 0.0f, 1u, dt);
    CHECK(u <= cfg.max_omega_rad_s + 1e-6f);
  }
  CHECK(fabsf(pid.integral) <= cfg.max_integral + 1e-6f);

  /* 4. Simulazione anello chiuso con disturbo di drift costante (w_drift = +0.25 rad/s) */
  HeadingCtrl_Init(&ctrl, &cfg, HEADING_MODE_HOLD);
  {
    float theta_true = 0.0f;
    float w_true = 0.0f;
    const float w_drift = 0.25f;
    for (i = 0; i < 250; i++) /* 5 s */
    {
      float w_cmd = HeadingCtrl_Step(&ctrl, 0.25f, 0.0f, theta_true, w_true, 1u, dt);
      w_true = w_cmd + w_drift;
      theta_true = Odometry_WrapPi(theta_true + w_true * dt);
    }
    CHECK(ctrl.hold_locked == 1u);
    CHECK(fabsf(theta_true) < 0.03f); /* drift quasi completamente annullato */
  }

  /* 5. Modalita' HEADING_MODE_TARGET (rotazione a +90 deg) */
  HeadingCtrl_Init(&ctrl, &cfg, HEADING_MODE_HOLD);
  HeadingCtrl_SetTargetYaw(&ctrl, 0.5f * ROVER_PI);
  {
    float theta_true = 0.0f;
    float w_true = 0.0f;
    for (i = 0; i < 250; i++)
    {
      w_true = HeadingCtrl_Step(&ctrl, 0.0f, 0.0f, theta_true, w_true, 1u, dt);
      theta_true = Odometry_WrapPi(theta_true + w_true * dt);
    }
    CHECK(nearf(theta_true, 0.5f * ROVER_PI, 0.03f));
  }
}

static void test_motion_ec_wrapper(void)
{
  Robokit_MotionEC_State mec;
  float acc_flat[3] = {0.0f, 0.0f, 1.0f};
  /* Body X=fwd, Y=left, Z=up: puntando a Nord magnetico -> mag_body = (+40, 0, -20) uT */
  float mag_north[3] = {40.0f, 0.0f, -20.0f};
  /* Puntando a Ovest (+90 deg CCW): Nord e' a destra (-Y body) -> mag_body = (0, -40, -20) uT */
  float mag_west[3]  = {0.0f, -40.0f, -20.0f};

  Robokit_MotionEC_Init(&mec, 50.0f);
  CHECK(mec.initialized == 1u);

  CHECK(Robokit_MotionEC_Update(&mec, acc_flat, mag_north, 0.02f, 1u, 1u) == 1u);
  CHECK(nearf(mec.heading_deg, 0.0f, 1.0f) || nearf(mec.heading_deg, 360.0f, 1.0f));
  CHECK(nearf(mec.yaw_rad, 0.0f, 0.02f));

  CHECK(Robokit_MotionEC_Update(&mec, acc_flat, mag_west, 0.02f, 1u, 1u) == 1u);
  CHECK(nearf(mec.heading_deg, 270.0f, 1.0f));
  CHECK(nearf(mec.yaw_rad, 0.5f * ROVER_PI, 0.02f));

  /* Disturbo magnetico (mag_valid == 0) */
  CHECK(Robokit_MotionEC_Update(&mec, acc_flat, mag_west, 0.02f, 1u, 0u) == 0u);
  CHECK(mec.valid == 0u);
}

int main(void)
{
  test_kinematics();
  test_odometry_midpoint_and_fusion();
  test_heading_pid_and_drift_rejection();
  test_motion_ec_wrapper();

  if (fails != 0)
  {
    printf("FALLITI %d test\n", fails);
    return 1;
  }
  printf("test_h7_kinematics: TUTTI I TEST PASSATI\n");
  return 0;
}
