/**
  ******************************************************************************
  * @file    robokit_sensors_test.c
  * @brief   Test al banco (STM32CubeIDE Live Watch + log CSV VCP) e controllo
  *          soglie configurabili per accelerometro, giroscopio (LSM6DSV16BX) e
  *          magnetometro (LIS2MDL) su Scheda H7.
  ******************************************************************************
  */

#include "robokit_sensors_test.h"
#include "custom_bus.h"
#include <math.h>
#include <stddef.h>
#include <stdio.h>
#if SENSORS_TEST_VCP_LOG
#include "usart.h"
#endif

#define H7_SNSR_MG_TO_G           0.001f
#define H7_SNSR_MG_TO_MPS2        0.00980665f
#define H7_SNSR_MDPS_TO_DPS       0.001f
#define H7_SNSR_MGAUSS_TO_UT      0.1f
#define H7_SNSR_UT_TO_MGAUSS      10.0f
#define H7_SNSR_MAX_DT_MS         500u

volatile H7SensorsTestState g_h7_sensors;

static uint8_t  i2c1_inited   = 0u;
static uint8_t  retry_armed   = 0u;
static uint32_t last_retry_ms = 0u;
static uint8_t  has_gyro_ts   = 0u;
static uint32_t last_gyro_ms  = 0u;

/* Stato calibrazione bias giroscopio */
static uint16_t bias_count      = 0u;
static float    bias_sum_x      = 0.0f;
static float    bias_sum_y      = 0.0f;
static float    bias_sum_z      = 0.0f;
static uint8_t  gyro_bias_fault = 0u;

/* Contatori debounce per allarmi operativi */
static uint16_t cnt_imu_fault      = 0u;
static uint16_t cnt_mag_fault      = 0u;
static uint16_t cnt_tilt_warn      = 0u;
static uint16_t cnt_tilt_stop      = 0u;
static uint16_t cnt_gyro_overspeed = 0u;
static uint8_t  tilt_warn_latched  = 0u;

static void reset_debounce_counters(void)
{
  cnt_imu_fault      = 0u;
  cnt_mag_fault      = 0u;
  cnt_tilt_warn      = 0u;
  cnt_tilt_stop      = 0u;
  cnt_gyro_overspeed = 0u;
  tilt_warn_latched  = 0u;
}

static uint8_t debounce_update(uint8_t cond, uint16_t *cnt, uint16_t limit)
{
  if (cond != 0u)
  {
    if (*cnt < limit)
    {
      (*cnt)++;
    }
    return (*cnt >= limit) ? 1u : 0u;
  }
  *cnt = 0u;
  return 0u;
}

static void clear_state(void)
{
  uint8_t i;

  g_h7_sensors.init_done        = 0u;
  g_h7_sensors.imu_ready        = 0u;
  g_h7_sensors.mag_ready        = 0u;
  g_h7_sensors.imu_addr         = 0u;
  g_h7_sensors.acc_init_ret     = BSP_ERROR_NO_INIT;
  g_h7_sensors.gyro_init_ret    = BSP_ERROR_NO_INIT;
  g_h7_sensors.mag_init_ret     = BSP_ERROR_NO_INIT;
  g_h7_sensors.init_retries     = 0u;
  g_h7_sensors.i2c1_found_count = 0u;
  for (i = 0u; i < H7_SNSR_I2C_SCAN_MAX; i++)
  {
    g_h7_sensors.i2c1_found_addr[i] = 0u;
  }

  g_h7_sensors.step_count = 0u;
  g_h7_sensors.acc_ok     = 0u;
  g_h7_sensors.acc_err    = 0u;
  g_h7_sensors.gyro_ok    = 0u;
  g_h7_sensors.gyro_err   = 0u;
  g_h7_sensors.mag_ok     = 0u;
  g_h7_sensors.mag_err    = 0u;
  g_h7_sensors.body_ok    = 0u;
  g_h7_sensors.body_err   = 0u;

  g_h7_sensors.acc_mg.x   = 0;
  g_h7_sensors.acc_mg.y   = 0;
  g_h7_sensors.acc_mg.z   = 0;
  g_h7_sensors.acc_mps2.x = 0.0f;
  g_h7_sensors.acc_mps2.y = 0.0f;
  g_h7_sensors.acc_mps2.z = 0.0f;
  g_h7_sensors.acc_norm_g = 0.0f;
  g_h7_sensors.roll_deg   = 0.0f;
  g_h7_sensors.pitch_deg  = 0.0f;
  g_h7_sensors.tilt_valid = 0u;

  g_h7_sensors.gyro_mdps.x     = 0;
  g_h7_sensors.gyro_mdps.y     = 0;
  g_h7_sensors.gyro_mdps.z     = 0;
  g_h7_sensors.gyro_dps.x      = 0.0f;
  g_h7_sensors.gyro_dps.y      = 0.0f;
  g_h7_sensors.gyro_dps.z      = 0.0f;
  g_h7_sensors.gyro_bias_dps.x = 0.0f;
  g_h7_sensors.gyro_bias_dps.y = 0.0f;
  g_h7_sensors.gyro_bias_dps.z = 0.0f;
  g_h7_sensors.gyro_bias_ready = 0u;
  g_h7_sensors.gyro_peak_dps   = 0.0f;
  g_h7_sensors.yaw_int_deg     = 0.0f;

  g_h7_sensors.imu_body.gx_rad_s = 0.0f;
  g_h7_sensors.imu_body.gy_rad_s = 0.0f;
  g_h7_sensors.imu_body.gz_rad_s = 0.0f;
  g_h7_sensors.imu_body.ax_g     = 0.0f;
  g_h7_sensors.imu_body.ay_g     = 0.0f;
  g_h7_sensors.imu_body.az_g     = 0.0f;

  g_h7_sensors.mag_mgauss.x    = 0;
  g_h7_sensors.mag_mgauss.y    = 0;
  g_h7_sensors.mag_mgauss.z    = 0;
  g_h7_sensors.mag_uT.x        = 0.0f;
  g_h7_sensors.mag_uT.y        = 0.0f;
  g_h7_sensors.mag_uT.z        = 0.0f;
  g_h7_sensors.mag_norm_uT     = 0.0f;
  g_h7_sensors.mag_cal_uT.x    = 0.0f;
  g_h7_sensors.mag_cal_uT.y    = 0.0f;
  g_h7_sensors.mag_cal_uT.z    = 0.0f;
  g_h7_sensors.mag_cal_norm_uT = 0.0f;
  g_h7_sensors.heading_deg     = 0.0f;
  g_h7_sensors.mag_valid       = 0u;

  g_h7_sensors.acc_drdy        = 0u;
  g_h7_sensors.gyro_drdy       = 0u;
  g_h7_sensors.mag_drdy        = 0u;
  g_h7_sensors.sanity_flags    = 0u;
  g_h7_sensors.alarm_flags     = 0u;
  g_h7_sensors.cmd_reset_stats = 0u;
  g_h7_sensors.cmd_reinit      = 0u;
}

static void i2c1_scan(void)
{
  uint8_t addr;
  uint8_t found = 0u;
  uint8_t i;

  if (i2c1_inited == 0u)
  {
    if (BSP_I2C1_Init() == BSP_ERROR_NONE)
    {
      i2c1_inited = 1u;
    }
  }

  for (i = 0u; i < H7_SNSR_I2C_SCAN_MAX; i++)
  {
    g_h7_sensors.i2c1_found_addr[i] = 0u;
  }

  for (addr = 0x08u; addr <= 0x77u; addr++)
  {
    if (BSP_I2C1_IsReady((uint16_t)((uint16_t)addr << 1), 1u) == BSP_ERROR_NONE)
    {
      if (found < H7_SNSR_I2C_SCAN_MAX)
      {
        g_h7_sensors.i2c1_found_addr[found] = addr;
      }
      found++;
    }
  }

  g_h7_sensors.i2c1_found_count = found;
}

static void try_init_sensors(void)
{
  int32_t ret_acc;
  int32_t ret_gyro;
  int32_t ret_mag;

  if (g_h7_sensors.imu_ready == 0u)
  {
    ret_acc = Robokit_Accel_Init(0.0f, 0);
    g_h7_sensors.acc_init_ret = ret_acc;

    ret_gyro = Robokit_Gyro_Init(0.0f, 0);
    g_h7_sensors.gyro_init_ret = ret_gyro;

    g_h7_sensors.imu_addr = Robokit_Imu_GetAddress();
    g_h7_sensors.imu_ready =
      ((ret_acc == BSP_ERROR_NONE) && (ret_gyro == BSP_ERROR_NONE)) ? 1u : 0u;
  }

  if (g_h7_sensors.mag_ready == 0u)
  {
    ret_mag = Robokit_Mag_Init(0.0f);
    g_h7_sensors.mag_init_ret = ret_mag;
    g_h7_sensors.mag_ready = (ret_mag == BSP_ERROR_NONE) ? 1u : 0u;
  }

  g_h7_sensors.init_done =
    ((g_h7_sensors.imu_ready != 0u) && (g_h7_sensors.mag_ready != 0u)) ? 1u : 0u;
}

void Robokit_SensorsTest_ResetStats(void)
{
  g_h7_sensors.step_count    = 0u;
  g_h7_sensors.acc_ok        = 0u;
  g_h7_sensors.acc_err       = 0u;
  g_h7_sensors.gyro_ok       = 0u;
  g_h7_sensors.gyro_err      = 0u;
  g_h7_sensors.mag_ok        = 0u;
  g_h7_sensors.mag_err       = 0u;
  g_h7_sensors.body_ok       = 0u;
  g_h7_sensors.body_err      = 0u;
  g_h7_sensors.gyro_peak_dps = 0.0f;
  g_h7_sensors.yaw_int_deg   = 0.0f;
  g_h7_sensors.alarm_flags   = 0u;
  has_gyro_ts                = 0u;
  reset_debounce_counters();
}

void Robokit_SensorsTest_Init(void)
{
  uint8_t flags = 0u;

  clear_state();
  retry_armed     = 0u;
  has_gyro_ts     = 0u;
  bias_count      = 0u;
  bias_sum_x      = 0.0f;
  bias_sum_y      = 0.0f;
  bias_sum_z      = 0.0f;
  gyro_bias_fault = 0u;
  reset_debounce_counters();

  i2c1_scan();
  try_init_sensors();

  if (g_h7_sensors.imu_ready == 0u)
  {
    flags |= H7_SNSR_FLAG_IMU_ERR;
  }
  if (g_h7_sensors.mag_ready == 0u)
  {
    flags |= H7_SNSR_FLAG_MAG_ERR;
  }
  g_h7_sensors.sanity_flags = flags;
}

void Robokit_SensorsTest_Step(uint32_t now_ms)
{
  uint8_t flags  = 0u;
  uint8_t alarms = 0u;
  uint8_t drdy;
  uint8_t imu_fault_cond      = 0u;
  uint8_t mag_fault_cond      = 0u;
  uint8_t tilt_stop_cond      = 0u;
  uint8_t gyro_overspeed_cond = 0u;

  if (g_h7_sensors.cmd_reinit != 0u)
  {
    g_h7_sensors.cmd_reinit = 0u;
    Robokit_SensorsTest_Init();
    return;
  }

  if (g_h7_sensors.cmd_reset_stats != 0u)
  {
    g_h7_sensors.cmd_reset_stats = 0u;
    Robokit_SensorsTest_ResetStats();
  }

  if (g_h7_sensors.init_done == 0u)
  {
    if (retry_armed == 0u)
    {
      last_retry_ms = now_ms;
      retry_armed = 1u;
    }
    else if ((uint32_t)(now_ms - last_retry_ms) >= H7_SNSR_INIT_RETRY_MS)
    {
      last_retry_ms = now_ms;
      g_h7_sensors.init_retries++;
      i2c1_scan();
      try_init_sensors();
      if (g_h7_sensors.init_done != 0u)
      {
        retry_armed = 0u;
      }
    }
  }

  g_h7_sensors.step_count++;

  /* --- IMU: accelerometro + giroscopio (LSM6DSV16BX) --- */
  if (g_h7_sensors.imu_ready != 0u)
  {
    Robokit_AccelAxes_t acc_mg;
    Robokit_AccelAxes_t acc_body_mg;
    Robokit_GyroAxes_t  gyro_mdps;
    Robokit_ImuBody_t   body;
    float ax_g, ay_g, az_g, acc_norm_g;
    float az_body_g = 1.0f;
    float roll_deg  = 0.0f;
    float pitch_deg = 0.0f;
    float max_tilt_deg;
    float gx_raw_dps, gy_raw_dps, gz_raw_dps;
    float gx_dps, gy_dps, gz_dps, gz_for_int, omega_norm;

    drdy = 0u;
    if (Robokit_Accel_IsDataReady(&drdy) == BSP_ERROR_NONE)
    {
      g_h7_sensors.acc_drdy = drdy;
    }

    if (Robokit_Accel_Read_mg(&acc_mg) == BSP_ERROR_NONE)
    {
      g_h7_sensors.acc_ok++;
      g_h7_sensors.acc_mg.x   = acc_mg.x;
      g_h7_sensors.acc_mg.y   = acc_mg.y;
      g_h7_sensors.acc_mg.z   = acc_mg.z;
      g_h7_sensors.acc_mps2.x = (float)acc_mg.x * H7_SNSR_MG_TO_MPS2;
      g_h7_sensors.acc_mps2.y = (float)acc_mg.y * H7_SNSR_MG_TO_MPS2;
      g_h7_sensors.acc_mps2.z = (float)acc_mg.z * H7_SNSR_MG_TO_MPS2;

      ax_g = (float)acc_mg.x * H7_SNSR_MG_TO_G;
      ay_g = (float)acc_mg.y * H7_SNSR_MG_TO_G;
      az_g = (float)acc_mg.z * H7_SNSR_MG_TO_G;
      acc_norm_g = sqrtf((ax_g * ax_g) + (ay_g * ay_g) + (az_g * az_g));
      g_h7_sensors.acc_norm_g = acc_norm_g;

      acc_body_mg.x = ROBOKIT_IMU_BODY_X(acc_mg.x, acc_mg.y, acc_mg.z);
      acc_body_mg.y = ROBOKIT_IMU_BODY_Y(acc_mg.x, acc_mg.y, acc_mg.z);
      acc_body_mg.z = ROBOKIT_IMU_BODY_Z(acc_mg.x, acc_mg.y, acc_mg.z);
      az_body_g = (float)acc_body_mg.z * H7_SNSR_MG_TO_G;

      if (Robokit_Accel_GetTiltDeg(&acc_body_mg, &roll_deg, &pitch_deg) == BSP_ERROR_NONE)
      {
        g_h7_sensors.roll_deg  = roll_deg;
        g_h7_sensors.pitch_deg = pitch_deg;
      }

      if ((acc_norm_g < H7_ACC_FAULT_NORM_MIN_G) || (acc_norm_g > H7_ACC_FAULT_NORM_MAX_G))
      {
        imu_fault_cond = 1u;
      }

      if ((acc_norm_g >= H7_ACC_TILT_GATE_MIN_G) && (acc_norm_g <= H7_ACC_TILT_GATE_MAX_G))
      {
        g_h7_sensors.tilt_valid = 1u;
      }
      else
      {
        g_h7_sensors.tilt_valid = 0u;
        flags |= H7_SNSR_FLAG_ACC_NORM_OUT;
      }

      max_tilt_deg = (fabsf(roll_deg) > fabsf(pitch_deg)) ? fabsf(roll_deg) : fabsf(pitch_deg);
      if (tilt_warn_latched == 0u)
      {
        if (debounce_update((max_tilt_deg > H7_ACC_TILT_WARN_ENTER_DEG) ? 1u : 0u,
                            &cnt_tilt_warn,
                            H7_SNSR_DEBOUNCE_WARN_STEPS) != 0u)
        {
          tilt_warn_latched = 1u;
        }
      }
      else
      {
        if (max_tilt_deg < H7_ACC_TILT_WARN_EXIT_DEG)
        {
          tilt_warn_latched = 0u;
          cnt_tilt_warn = 0u;
        }
      }

      if ((max_tilt_deg > H7_ACC_TILT_STOP_DEG) || (az_body_g < H7_ACC_AZ_STOP_MIN_G))
      {
        tilt_stop_cond = 1u;
      }
    }
    else
    {
      g_h7_sensors.acc_err++;
      g_h7_sensors.tilt_valid = 0u;
      flags |= H7_SNSR_FLAG_IMU_ERR;
      imu_fault_cond = 1u;
    }

    drdy = 0u;
    if (Robokit_Gyro_IsDataReady(&drdy) == BSP_ERROR_NONE)
    {
      g_h7_sensors.gyro_drdy = drdy;
    }

    if (Robokit_Gyro_Read_mdps(&gyro_mdps) == BSP_ERROR_NONE)
    {
      g_h7_sensors.gyro_ok++;
      g_h7_sensors.gyro_mdps.x = gyro_mdps.x;
      g_h7_sensors.gyro_mdps.y = gyro_mdps.y;
      g_h7_sensors.gyro_mdps.z = gyro_mdps.z;

      gx_raw_dps = (float)gyro_mdps.x * H7_SNSR_MDPS_TO_DPS;
      gy_raw_dps = (float)gyro_mdps.y * H7_SNSR_MDPS_TO_DPS;
      gz_raw_dps = (float)gyro_mdps.z * H7_SNSR_MDPS_TO_DPS;

      /* Calibrazione automatica bias a riposo all'avvio */
      if (g_h7_sensors.gyro_bias_ready == 0u)
      {
        if ((fabsf(gx_raw_dps) <= H7_GYRO_BIAS_STILL_DPS) &&
            (fabsf(gy_raw_dps) <= H7_GYRO_BIAS_STILL_DPS) &&
            (fabsf(gz_raw_dps) <= H7_GYRO_BIAS_STILL_DPS))
        {
          bias_sum_x += gx_raw_dps;
          bias_sum_y += gy_raw_dps;
          bias_sum_z += gz_raw_dps;
          bias_count++;
          if (bias_count >= H7_GYRO_BIAS_SAMPLES)
          {
            float inv = 1.0f / (float)bias_count;
            float bx = bias_sum_x * inv;
            float by = bias_sum_y * inv;
            float bz = bias_sum_z * inv;
            g_h7_sensors.gyro_bias_dps.x = bx;
            g_h7_sensors.gyro_bias_dps.y = by;
            g_h7_sensors.gyro_bias_dps.z = bz;
            g_h7_sensors.gyro_bias_ready = 1u;
            if ((fabsf(bx) > H7_GYRO_BIAS_MAX_VALID_DPS) ||
                (fabsf(by) > H7_GYRO_BIAS_MAX_VALID_DPS) ||
                (fabsf(bz) > H7_GYRO_BIAS_MAX_VALID_DPS))
            {
              gyro_bias_fault = 1u;
            }
          }
        }
        gx_dps = gx_raw_dps;
        gy_dps = gy_raw_dps;
        gz_dps = gz_raw_dps;
      }
      else
      {
        gx_dps = gx_raw_dps - g_h7_sensors.gyro_bias_dps.x;
        gy_dps = gy_raw_dps - g_h7_sensors.gyro_bias_dps.y;
        gz_dps = gz_raw_dps - g_h7_sensors.gyro_bias_dps.z;
      }

      g_h7_sensors.gyro_dps.x = gx_dps;
      g_h7_sensors.gyro_dps.y = gy_dps;
      g_h7_sensors.gyro_dps.z = gz_dps;

      omega_norm = sqrtf((gx_dps * gx_dps) + (gy_dps * gy_dps) + (gz_dps * gz_dps));
      if (omega_norm > g_h7_sensors.gyro_peak_dps)
      {
        g_h7_sensors.gyro_peak_dps = omega_norm;
      }

      gz_for_int = gz_dps;
      if ((g_h7_sensors.gyro_bias_ready != 0u) && (fabsf(gz_for_int) < H7_GYRO_DEADBAND_DPS))
      {
        gz_for_int = 0.0f;
      }

      if (has_gyro_ts != 0u)
      {
        uint32_t dt_ms = (uint32_t)(now_ms - last_gyro_ms);
        if ((dt_ms > 0u) && (dt_ms <= H7_SNSR_MAX_DT_MS))
        {
          g_h7_sensors.yaw_int_deg += gz_for_int * ((float)dt_ms * 0.001f);
        }
      }
      last_gyro_ms = now_ms;
      has_gyro_ts  = 1u;

      if ((fabsf(gx_dps) > H7_GYRO_STATIC_HIGH_DPS) ||
          (fabsf(gy_dps) > H7_GYRO_STATIC_HIGH_DPS) ||
          (fabsf(gz_dps) > H7_GYRO_STATIC_HIGH_DPS))
      {
        flags |= H7_SNSR_FLAG_GYRO_HIGH;
      }

      if (fabsf(gz_dps) > H7_GYRO_OVERSPEED_DPS)
      {
        gyro_overspeed_cond = 1u;
      }
      if (gyro_bias_fault != 0u)
      {
        imu_fault_cond = 1u;
      }
    }
    else
    {
      g_h7_sensors.gyro_err++;
      has_gyro_ts = 0u;
      flags |= H7_SNSR_FLAG_IMU_ERR;
      imu_fault_cond = 1u;
    }

    if (Robokit_Imu_ReadBody(&body) == BSP_ERROR_NONE)
    {
      g_h7_sensors.body_ok++;
      g_h7_sensors.imu_body.gx_rad_s = body.gx_rad_s;
      g_h7_sensors.imu_body.gy_rad_s = body.gy_rad_s;
      g_h7_sensors.imu_body.gz_rad_s = body.gz_rad_s;
      g_h7_sensors.imu_body.ax_g     = body.ax_g;
      g_h7_sensors.imu_body.ay_g     = body.ay_g;
      g_h7_sensors.imu_body.az_g     = body.az_g;
    }
    else
    {
      g_h7_sensors.body_err++;
      flags |= H7_SNSR_FLAG_IMU_ERR;
      imu_fault_cond = 1u;
    }
  }
  else
  {
    g_h7_sensors.tilt_valid = 0u;
    has_gyro_ts = 0u;
    flags |= H7_SNSR_FLAG_IMU_ERR;
    imu_fault_cond = 1u;
  }

  /* --- Magnetometro (LIS2MDL) --- */
  if (g_h7_sensors.mag_ready != 0u)
  {
    Robokit_MagAxes_t mag_mgauss;
    Robokit_MagAxes_t mag_cal_mgauss;
    float mx_uT, my_uT, mz_uT, mag_norm_uT;
    float cx_uT, cy_uT, cz_uT, mag_cal_norm_uT;

    drdy = 0u;
    if (Robokit_Mag_IsDataReady(&drdy) == BSP_ERROR_NONE)
    {
      g_h7_sensors.mag_drdy = drdy;
    }

    if (Robokit_Mag_Read_mgauss(&mag_mgauss) == BSP_ERROR_NONE)
    {
      g_h7_sensors.mag_ok++;
      g_h7_sensors.mag_mgauss.x = mag_mgauss.x;
      g_h7_sensors.mag_mgauss.y = mag_mgauss.y;
      g_h7_sensors.mag_mgauss.z = mag_mgauss.z;

      mx_uT = (float)mag_mgauss.x * H7_SNSR_MGAUSS_TO_UT;
      my_uT = (float)mag_mgauss.y * H7_SNSR_MGAUSS_TO_UT;
      mz_uT = (float)mag_mgauss.z * H7_SNSR_MGAUSS_TO_UT;
      g_h7_sensors.mag_uT.x = mx_uT;
      g_h7_sensors.mag_uT.y = my_uT;
      g_h7_sensors.mag_uT.z = mz_uT;

      mag_norm_uT = sqrtf((mx_uT * mx_uT) + (my_uT * my_uT) + (mz_uT * mz_uT));
      g_h7_sensors.mag_norm_uT = mag_norm_uT;

      if ((mag_norm_uT < H7_MAG_FAULT_MIN_UT) || (mag_norm_uT > H7_MAG_FAULT_MAX_UT))
      {
        mag_fault_cond = 1u;
      }

#if H7_MAG_HARD_IRON_ENABLE
      cx_uT = mx_uT - H7_MAG_OFFSET_X_UT;
      cy_uT = my_uT - H7_MAG_OFFSET_Y_UT;
      cz_uT = mz_uT - H7_MAG_OFFSET_Z_UT;
#else
      cx_uT = mx_uT;
      cy_uT = my_uT;
      cz_uT = mz_uT;
#endif
      g_h7_sensors.mag_cal_uT.x = cx_uT;
      g_h7_sensors.mag_cal_uT.y = cy_uT;
      g_h7_sensors.mag_cal_uT.z = cz_uT;

      mag_cal_norm_uT = sqrtf((cx_uT * cx_uT) + (cy_uT * cy_uT) + (cz_uT * cz_uT));
      g_h7_sensors.mag_cal_norm_uT = mag_cal_norm_uT;

      mag_cal_mgauss.x = (int32_t)(cx_uT * H7_SNSR_UT_TO_MGAUSS);
      mag_cal_mgauss.y = (int32_t)(cy_uT * H7_SNSR_UT_TO_MGAUSS);
      mag_cal_mgauss.z = (int32_t)(cz_uT * H7_SNSR_UT_TO_MGAUSS);
      g_h7_sensors.heading_deg = Robokit_Mag_ComputeHeadingDeg(&mag_cal_mgauss);

      if ((mag_cal_norm_uT >= H7_MAG_VALID_MIN_UT) && (mag_cal_norm_uT <= H7_MAG_VALID_MAX_UT))
      {
        g_h7_sensors.mag_valid = 1u;
      }
      else
      {
        g_h7_sensors.mag_valid = 0u;
        flags  |= H7_SNSR_FLAG_MAG_NORM_OUT;
        alarms |= H7_SNSR_ALARM_MAG_DISTURBED;
      }
    }
    else
    {
      g_h7_sensors.mag_err++;
      g_h7_sensors.mag_valid = 0u;
      flags |= H7_SNSR_FLAG_MAG_ERR;
      mag_fault_cond = 1u;
    }
  }
  else
  {
    g_h7_sensors.mag_valid = 0u;
    flags |= H7_SNSR_FLAG_MAG_ERR;
    mag_fault_cond = 1u;
  }

  /* --- Aggiornamento allarmi debounced --- */
  if (debounce_update(imu_fault_cond, &cnt_imu_fault, H7_SNSR_DEBOUNCE_WARN_STEPS) != 0u)
  {
    alarms |= H7_SNSR_ALARM_IMU_FAULT;
  }
  if (debounce_update(mag_fault_cond, &cnt_mag_fault, H7_SNSR_DEBOUNCE_WARN_STEPS) != 0u)
  {
    alarms |= H7_SNSR_ALARM_MAG_FAULT;
  }
  if (tilt_warn_latched != 0u)
  {
    alarms |= H7_SNSR_ALARM_TILT_WARN;
  }
  if (debounce_update(tilt_stop_cond, &cnt_tilt_stop, H7_SNSR_DEBOUNCE_STOP_STEPS) != 0u)
  {
    alarms |= H7_SNSR_ALARM_TILT_STOP;
  }
  if (debounce_update(gyro_overspeed_cond, &cnt_gyro_overspeed, H7_SNSR_DEBOUNCE_WARN_STEPS) != 0u)
  {
    alarms |= H7_SNSR_ALARM_GYRO_OVERSPEED;
  }

  g_h7_sensors.sanity_flags = flags;
  g_h7_sensors.alarm_flags  = alarms;

#if SENSORS_TEST_VCP_LOG
  if ((g_h7_sensors.step_count & 1u) == 0u)
  {
    char line[128];
    int n = Robokit_SensorsTest_FormatCsv(now_ms, line, sizeof(line));
    if (n > 0)
    {
      (void)HAL_UART_Transmit(&huart3, (uint8_t *)line, (uint16_t)n, 20u);
    }
  }
#endif
}

int Robokit_SensorsTest_FormatCsv(uint32_t now_ms, char *buf, size_t buf_size)
{
  int n;

  if ((buf == NULL) || (buf_size == 0u))
  {
    return 0;
  }

  n = snprintf(buf, buf_size,
               "S,%lu,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%ld\r\n",
               (unsigned long)now_ms,
               (long)g_h7_sensors.acc_mg.x,
               (long)g_h7_sensors.acc_mg.y,
               (long)g_h7_sensors.acc_mg.z,
               (long)g_h7_sensors.gyro_mdps.x,
               (long)g_h7_sensors.gyro_mdps.y,
               (long)g_h7_sensors.gyro_mdps.z,
               (long)g_h7_sensors.mag_mgauss.x,
               (long)g_h7_sensors.mag_mgauss.y,
               (long)g_h7_sensors.mag_mgauss.z);
  if ((n <= 0) || ((size_t)n >= buf_size))
  {
    return 0;
  }
  return n;
}
