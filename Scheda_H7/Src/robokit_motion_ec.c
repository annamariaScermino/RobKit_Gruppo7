/**
  ******************************************************************************
  * @file    robokit_motion_ec.c
  * @brief   Wrapper Sensor Fusion ST MotionEC (eCompass) per Scheda H7.
  ******************************************************************************
  */

#include "robokit_motion_ec.h"
#include <math.h>
#include <stddef.h>
#include <string.h>

#ifndef ROBOKIT_MOTION_EC_USE_STUB
#include "motion_ec.h"
#ifdef STM32H725xx
#include "stm32h7xx_hal.h"
#endif
#endif

#define MEC_PI            3.14159265358979323846f
#define MEC_DEG_TO_RAD    (MEC_PI / 180.0f)
#define MEC_RAD_TO_DEG    (180.0f / MEC_PI)
#define MEC_UT_TO_UNIT    (1.0f / 50.0f)  /* MotionEC richiede [uT / 50] */
#define MEC_VERT_TOL_DEG  5.0f

static float wrap_pi(float a)
{
  if (!isfinite(a))
  {
    return 0.0f;
  }
  a = fmodf(a + MEC_PI, 2.0f * MEC_PI);
  if (a <= 0.0f)
  {
    a += 2.0f * MEC_PI;
  }
  return a - MEC_PI;
}

static uint8_t vec3_finite(const float v[3])
{
  return (isfinite(v[0]) && isfinite(v[1]) && isfinite(v[2])) ? 1u : 0u;
}

#ifndef ROBOKIT_MOTION_EC_USE_STUB
static void q_conjug(float q_conj[4], const float q_src[4])
{
  q_conj[0] = -q_src[0];
  q_conj[1] = -q_src[1];
  q_conj[2] = -q_src[2];
  q_conj[3] =  q_src[3];
}

static void q_multiply(float q_res[4], const float q_a[4], const float q_b[4])
{
  q_res[0] = q_a[3] * q_b[0] + q_a[0] * q_b[3] + q_a[1] * q_b[2] - q_a[2] * q_b[1];
  q_res[1] = q_a[3] * q_b[1] + q_a[1] * q_b[3] + q_a[2] * q_b[0] - q_a[0] * q_b[2];
  q_res[2] = q_a[3] * q_b[2] + q_a[2] * q_b[3] + q_a[0] * q_b[1] - q_a[1] * q_b[0];
  q_res[3] = q_a[3] * q_b[3] - q_a[0] * q_b[0] - q_a[1] * q_b[1] - q_a[2] * q_b[2];
}

static void v_rotate(float v_new[3], const float q_rot[4], const float v_old[3])
{
  float q_old[4];
  float q_new[4];
  float q_rot_inv[4];
  float q_temp[4];

  q_old[0] = v_old[0];
  q_old[1] = v_old[1];
  q_old[2] = v_old[2];
  q_old[3] = 0.0f;

  q_conjug(q_rot_inv, q_rot);
  q_multiply(q_temp, q_old, q_rot_inv);
  q_multiply(q_new, q_rot, q_temp);

  v_new[0] = q_new[0];
  v_new[1] = q_new[1];
  v_new[2] = q_new[2];
}

/* Algoritmo ufficiale ST motion_ec_manager.c: proietta l'asse North (0,1,0) */
static uint8_t calc_heading_from_quat(const float quaternion[4], float *heading_deg)
{
  const float v_base[3] = {0.0f, 1.0f, 0.0f};
  float v_head[3];
  float tol = sinf(MEC_VERT_TOL_DEG * MEC_DEG_TO_RAD);
  float h;

  v_rotate(v_head, quaternion, v_base);
  if ((v_head[0] > -tol) && (v_head[0] < tol) &&
      (v_head[1] > -tol) && (v_head[1] < tol))
  {
    *heading_deg = 0.0f;
    return 0u;
  }

  h = atan2f(v_head[0], v_head[1]) * MEC_RAD_TO_DEG;
  if (h < 0.0f)
  {
    h += 360.0f;
  }
  if (h >= 360.0f)
  {
    h -= 360.0f;
  }
  *heading_deg = h;
  return 1u;
}
#endif

void Robokit_MotionEC_Init(Robokit_MotionEC_State *st, float freq_hz)
{
  float f = (isfinite(freq_hz) && (freq_hz > 0.0f)) ? freq_hz : 50.0f;

  if (st == NULL)
  {
    return;
  }

  memset(st, 0, sizeof(*st));
  st->freq_hz = f;

#ifndef ROBOKIT_MOTION_EC_USE_STUB
#ifdef STM32H725xx
  /* MotionEC verifica la periferica hardware CRC durante MotionEC_Initialize */
  __HAL_RCC_CRC_CLK_ENABLE();
#endif
  MotionEC_Initialize(MEC_MCU_STM32, &f);
  MotionEC_SetOrientationEnable(MEC_ENABLE);
  MotionEC_SetVirtualGyroEnable(MEC_ENABLE);
  MotionEC_SetGravityEnable(MEC_ENABLE);
  MotionEC_SetLinearAccEnable(MEC_ENABLE);
  (void)MotionEC_GetLibVersion(st->lib_version);
  st->lib_version[ROBOKIT_MEC_VER_LEN - 1u] = '\0';
#else
  strncpy(st->lib_version, "MotionEC_HOST_STUB", ROBOKIT_MEC_VER_LEN - 1u);
  st->lib_version[ROBOKIT_MEC_VER_LEN - 1u] = '\0';
#endif

  st->initialized = 1u;
}

uint8_t Robokit_MotionEC_Update(Robokit_MotionEC_State *st,
                                const float acc_body_g[3],
                                const float mag_body_uT[3],
                                float dt_s,
                                uint8_t acc_valid,
                                uint8_t mag_valid)
{
  float acc_enu[3];
  float mag_enu[3];

  if ((st == NULL) || (st->initialized == 0u) ||
      (acc_body_g == NULL) || (mag_body_uT == NULL))
  {
    return 0u;
  }

  if ((acc_valid == 0u) || (mag_valid == 0u) ||
      (vec3_finite(acc_body_g) == 0u) || (vec3_finite(mag_body_uT) == 0u) ||
      !isfinite(dt_s) || (dt_s <= 0.0f))
  {
    st->valid = 0u;
    return 0u;
  }

  /* Mappatura Body (X avanti, Y sinistra, Z su) -> ENU (East=-Y, North=+X, Up=+Z) */
  acc_enu[0] = -acc_body_g[1];
  acc_enu[1] =  acc_body_g[0];
  acc_enu[2] =  acc_body_g[2];

  mag_enu[0] = -mag_body_uT[1] * MEC_UT_TO_UNIT;
  mag_enu[1] =  mag_body_uT[0] * MEC_UT_TO_UNIT;
  mag_enu[2] =  mag_body_uT[2] * MEC_UT_TO_UNIT;

#ifndef ROBOKIT_MOTION_EC_USE_STUB
  {
    MEC_input_t  data_in;
    MEC_output_t data_out;
    float heading_deg = 0.0f;
    uint8_t h_ok;

    data_in.acc[0] = acc_enu[0];
    data_in.acc[1] = acc_enu[1];
    data_in.acc[2] = acc_enu[2];
    data_in.mag[0] = mag_enu[0];
    data_in.mag[1] = mag_enu[1];
    data_in.mag[2] = mag_enu[2];
    data_in.deltatime_s = dt_s;

    memset(&data_out, 0, sizeof(data_out));
    MotionEC_Run(&data_in, &data_out);

    memcpy(st->quaternion, data_out.quaternion, sizeof(st->quaternion));
    memcpy(st->euler_deg,  data_out.euler,      sizeof(st->euler_deg));
    memcpy(st->i_gyro_dps, data_out.i_gyro,     sizeof(st->i_gyro_dps));
    memcpy(st->gravity_g,  data_out.gravity,    sizeof(st->gravity_g));
    memcpy(st->linear_g,   data_out.linear,     sizeof(st->linear_g));

    h_ok = calc_heading_from_quat(data_out.quaternion, &heading_deg);
    if ((h_ok == 0u) || !isfinite(heading_deg))
    {
      st->valid = 0u;
      return 0u;
    }

    st->heading_deg = heading_deg;
    st->yaw_rad     = wrap_pi(-heading_deg * MEC_DEG_TO_RAD);
    st->valid       = 1u;
    st->run_count++;
    return 1u;
  }
#else
  /* eCompass analitico tilt-compensated in ENU per test su PC */
  {
    float u_norm = sqrtf(acc_enu[0] * acc_enu[0] + acc_enu[1] * acc_enu[1] + acc_enu[2] * acc_enu[2]);
    float u[3], e_vec[3], n_vec[3];
    float e_norm, h_deg;
    float tol = sinf(MEC_VERT_TOL_DEG * MEC_DEG_TO_RAD);

    if (u_norm < 1e-4f)
    {
      st->valid = 0u;
      return 0u;
    }
    u[0] = acc_enu[0] / u_norm;
    u[1] = acc_enu[1] / u_norm;
    u[2] = acc_enu[2] / u_norm;

    /* East = mag x up */
    e_vec[0] = mag_enu[1] * u[2] - mag_enu[2] * u[1];
    e_vec[1] = mag_enu[2] * u[0] - mag_enu[0] * u[2];
    e_vec[2] = mag_enu[0] * u[1] - mag_enu[1] * u[0];
    e_norm = sqrtf(e_vec[0] * e_vec[0] + e_vec[1] * e_vec[1] + e_vec[2] * e_vec[2]);
    if (e_norm < 1e-5f)
    {
      st->valid = 0u;
      return 0u;
    }
    e_vec[0] /= e_norm;
    e_vec[1] /= e_norm;
    e_vec[2] /= e_norm;

    /* North = up x East */
    n_vec[0] = u[1] * e_vec[2] - u[2] * e_vec[1];
    n_vec[1] = u[2] * e_vec[0] - u[0] * e_vec[2];
    n_vec[2] = u[0] * e_vec[1] - u[1] * e_vec[0];

    if ((fabsf(e_vec[1]) < tol) && (fabsf(n_vec[1]) < tol))
    {
      st->valid = 0u;
      return 0u;
    }

    h_deg = atan2f(e_vec[1], n_vec[1]) * MEC_RAD_TO_DEG;
    if (h_deg < 0.0f)
    {
      h_deg += 360.0f;
    }
    if (h_deg >= 360.0f)
    {
      h_deg -= 360.0f;
    }

    st->heading_deg  = h_deg;
    st->yaw_rad      = wrap_pi(-h_deg * MEC_DEG_TO_RAD);
    st->euler_deg[0] = h_deg;
    st->euler_deg[1] = asinf(-u[1]) * MEC_RAD_TO_DEG;
    st->euler_deg[2] = atan2f(u[0], u[2]) * MEC_RAD_TO_DEG;
    st->gravity_g[0] = u[0];
    st->gravity_g[1] = u[1];
    st->gravity_g[2] = u[2];
    st->valid        = 1u;
    st->run_count++;
    return 1u;
  }
#endif
}
