/**
 * @file    imu_tilt.c
 * @brief   Calcolo angoli di Pitch e Roll dall'accelerometro LSM6DSV16BX.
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

  /* Valutazione soglie EDC */
  if (out->pitch_deg > IMU_PITCH_UPHILL_ESTOP_DEG)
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
