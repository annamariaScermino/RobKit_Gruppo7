#ifdef UNIT_TEST_PC
#include <stdio.h>
#include <assert.h>
#include "imu_tilt.h"

int main(void)
{
  ImuTilt_t out;
  ImuTilt_Debounce_t flt;
  uint8_t i;

  /* 1. Piano (0 deg) */
  ImuTilt_Update(0.0f, 0.0f, 1.0f, &out);
  printf("Piano:       pitch=%.2f deg, roll=%.2f deg, state=%d\n", out.pitch_deg, out.roll_deg, out.state);
  assert(out.state == IMU_TILT_OK);

  /* 2. Salita (+30 deg > +20 deg) -> Arresto d'emergenza */
  ImuTilt_Update(-0.5f, 0.0f, 0.866f, &out);
  printf("Salita +30:  pitch=%.2f deg, roll=%.2f deg, state=%d\n", out.pitch_deg, out.roll_deg, out.state);
  assert(out.state == IMU_TILT_EMERGENCY_STOP);

  /* 3. Discesa (-30 deg < -20 deg) -> Frenata dinamica */
  ImuTilt_Update(0.5f, 0.0f, 0.866f, &out);
  printf("Discesa -30: pitch=%.2f deg, roll=%.2f deg, state=%d\n", out.pitch_deg, out.roll_deg, out.state);
  assert(out.state == IMU_TILT_DYNAMIC_BRAKE);

  /* 4. Rollio laterale (+30 deg > 20 deg) -> Arresto d'emergenza */
  ImuTilt_Update(0.0f, 0.5f, 0.866f, &out);
  printf("Rollio +30:  pitch=%.2f deg, roll=%.2f deg, state=%d\n", out.pitch_deg, out.roll_deg, out.state);
  assert(out.state == IMU_TILT_EMERGENCY_STOP);

  /* 5. Gating sulla norma (tilt_valid == 0): non deve scattare */
  ImuTilt_DebounceInit(&flt);
  for (i = 0u; i < 10u; i++)
  {
    assert(ImuTilt_Step(-0.5f, 0.0f, 0.866f, 0u, &flt) == IMU_TILT_OK);
  }

  /* 6. Debounce: servono IMU_TILT_DEBOUNCE_CYCLES (5) cicli validi consecutivi */
  for (i = 0u; i < (IMU_TILT_DEBOUNCE_CYCLES - 1u); i++)
  {
    assert(ImuTilt_Step(-0.5f, 0.0f, 0.866f, 1u, &flt) == IMU_TILT_OK);
  }
  assert(ImuTilt_Step(-0.5f, 0.0f, 0.866f, 1u, &flt) == IMU_TILT_EMERGENCY_STOP);

  /* 7. Rientro in piano: reset immediato */
  assert(ImuTilt_Step(0.0f, 0.0f, 1.0f, 1u, &flt) == IMU_TILT_OK);

  /* 8. Debounce frenata dinamica in discesa */
  for (i = 0u; i < (IMU_TILT_DEBOUNCE_CYCLES - 1u); i++)
  {
    assert(ImuTilt_Step(0.5f, 0.0f, 0.866f, 1u, &flt) == IMU_TILT_OK);
  }
  assert(ImuTilt_Step(0.5f, 0.0f, 0.866f, 1u, &flt) == IMU_TILT_DYNAMIC_BRAKE);

  printf("Tutti i test superati!\n");
  return 0;
}
#endif /* UNIT_TEST_PC */
