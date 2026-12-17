/**
 * @file    imu_tilt.c
 * @brief   Calcolo angoli di Pitch e Roll dall'accelerometro LSM6DSV16BX
 *          con gating sulla norma e debounce temporale.
 */
#include "imu_tilt.h"
#include <math.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

#define RAD_TO_DEG (180.0f / (float)M_PI)

void ImuTilt_Update(float ax, float ay, float az, ImuTilt_t *out)
{
  if (out == 0)
  {
    return;
  }

  /* Calcolo Pitch e Roll dall'accelerometro (indipendente dall'unità: mg o m/s^2) */
  float denom = sqrtf((ay * ay) + (az * az));
  out->pitch_deg = atan2f(-ax, denom) * RAD_TO_DEG;
  out->roll_deg  = atan2f(ay, az) * RAD_TO_DEG;

  /* Valutazione soglie EDC: salita/rollio -> emergenza, discesa -> frenata dinamica */
  if ((out->pitch_deg > IMU_PITCH_UPHILL_ESTOP_DEG) ||
      (fabsf(out->roll_deg) > IMU_ROLL_ESTOP_DEG))
  {
    out->state = IMU_TILT_EMERGENCY_STOP;
  }
  else if (out->pitch_deg < IMU_PITCH_DOWNHILL_BRAKE_DEG)
  {
    out->state = IMU_TILT_DYNAMIC_BRAKE;
  }
  else
  {
    out->state = IMU_TILT_OK;
  }
}

void ImuTilt_DebounceInit(ImuTilt_Debounce_t *ctx)
{
  if (ctx == 0)
  {
    return;
  }
  ctx->raw.pitch_deg = 0.0f;
  ctx->raw.roll_deg  = 0.0f;
  ctx->raw.state     = IMU_TILT_OK;
  ctx->debounced_state = IMU_TILT_OK;
  ctx->estop_cnt     = 0u;
  ctx->brake_cnt     = 0u;
}

ImuTiltState_t ImuTilt_Step(float ax, float ay, float az, uint8_t tilt_valid, ImuTilt_Debounce_t *ctx)
{
  if (ctx == 0)
  {
    return IMU_TILT_OK;
  }

  ImuTilt_Update(ax, ay, az, &ctx->raw);

  /* Gating sulla norma: ignora campioni affetti da urti/accelerazioni dinamiche */
  if (tilt_valid == 0u)
  {
    return ctx->debounced_state;
  }

  if (ctx->raw.state == IMU_TILT_EMERGENCY_STOP)
  {
    ctx->brake_cnt = 0u;
    if (ctx->estop_cnt < IMU_TILT_DEBOUNCE_CYCLES)
    {
      ctx->estop_cnt++;
    }
    if (ctx->estop_cnt >= IMU_TILT_DEBOUNCE_CYCLES)
    {
      ctx->debounced_state = IMU_TILT_EMERGENCY_STOP;
    }
  }
  else if (ctx->raw.state == IMU_TILT_DYNAMIC_BRAKE)
  {
    ctx->estop_cnt = 0u;
    if (ctx->brake_cnt < IMU_TILT_DEBOUNCE_CYCLES)
    {
      ctx->brake_cnt++;
    }
    if (ctx->brake_cnt >= IMU_TILT_DEBOUNCE_CYCLES)
    {
      ctx->debounced_state = IMU_TILT_DYNAMIC_BRAKE;
    }
  }
  else
  {
    ctx->estop_cnt       = 0u;
    ctx->brake_cnt       = 0u;
    ctx->debounced_state = IMU_TILT_OK;
  }

  return ctx->debounced_state;
}
