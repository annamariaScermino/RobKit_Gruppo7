#ifdef UNIT_TEST_PC
#include <stdio.h>
#include <assert.h>
#include "imu_tilt.h"

int main(void)
{
  ImuTilt_t out;

  /* 1. Piano (0 deg) */
  ImuTilt_Update(0.0f, 0.0f, 1000.0f, &out);
  printf("Piano:       pitch=%.2f deg, roll=%.2f deg, state=%d\n", out.pitch_deg, out.roll_deg, out.state);
  assert(out.state == IMU_TILT_OK);

  /* 2. Salita (+30 deg > +20 deg) -> Arresto d'emergenza */
  ImuTilt_Update(-500.0f, 0.0f, 866.0f, &out);
  printf("Salita +30:  pitch=%.2f deg, roll=%.2f deg, state=%d\n", out.pitch_deg, out.roll_deg, out.state);
  assert(out.state == IMU_TILT_EMERGENCY_STOP);

  /* 3. Discesa (-30 deg < -20 deg) -> Frenata dinamica */
  ImuTilt_Update(500.0f, 0.0f, 866.0f, &out);
  printf("Discesa -30: pitch=%.2f deg, roll=%.2f deg, state=%d\n", out.pitch_deg, out.roll_deg, out.state);
  assert(out.state == IMU_TILT_DYNAMIC_BRAKE);

  printf("Tutti i test superati!\n");
  return 0;
}
#endif /* UNIT_TEST_PC */
