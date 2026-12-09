/**
 * @file    test_sensor_fusion.c
 * @brief   Test di sensor_fusion, si eseguono sul PC (non sulla scheda).
 *
 * Dalla radice del repo (bash):
 *   clang -std=c99 -Wall -Wextra -IScheda_H7/Inc test_host/test_sensor_fusion.c \
 *         Scheda_H7/Src/sensor_fusion.c -o test_host/test_sensor_fusion.exe
 *   test_host/test_sensor_fusion.exe      -> deve stampare "ALL PASS"
 */
#include <stdio.h>
#include <string.h>
#include <math.h>
#include "sensor_fusion.h"

#define SF_PI 3.14159265f

static int failures = 0;

#define CHECK(cond)                                                    \
  do {                                                                 \
    if (!(cond)) {                                                     \
      printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond);           \
      failures++;                                                      \
    }                                                                  \
  } while (0)

#define CHECK_NEAR(a, b, tol) CHECK(fabsf((float)(a) - (float)(b)) <= (float)(tol))

/* Ingresso con solo il gyro valido. */
static SfInput gyro_input(float gz)
{
  SfInput in;
  memset(&in, 0, sizeof in);
  in.gz_rad_s = gz;
  in.gyro_ok = 1u;
  return in;
}

static void test_wrap(void)
{
  CHECK_NEAR(sf_wrap_pi(1.5f * SF_PI), -0.5f * SF_PI, 1e-5f);
  CHECK_NEAR(sf_wrap_pi(-1.5f * SF_PI), 0.5f * SF_PI, 1e-5f);
  CHECK_NEAR(sf_wrap_pi(SF_PI), SF_PI, 1e-5f);
}

static void test_gyro_integration(void)
{
  SfState s;
  SfInput in = gyro_input(0.1f);
  int i;
  sf_init(&s, NULL, NULL);
  for (i = 0; i < 50; i++) sf_step(&s, &in);
  CHECK_NEAR(s.yaw, 0.1f, 1e-4f);
}

static void test_wrap_crossing(void)
{
  SfState s;
  SfInput in = gyro_input(0.0349f);
  int i;
  sf_init(&s, NULL, NULL);
  s.yaw = 179.0f * SF_PI / 180.0f;
  for (i = 0; i < 50; i++) sf_step(&s, &in);
  CHECK_NEAR(sf_yaw_cdeg(&s), -17900, 20);
}

static void test_odo_fallback(void)
{
  SfState s;
  SfInput in;
  int i;
  memset(&in, 0, sizeof in);
  in.odo_ok = 1u;
  in.rpm_l = 0.0f;
  in.rpm_r = 10.0f;
  sf_init(&s, NULL, NULL);
  for (i = 0; i < 50; i++) sf_step(&s, &in);
  CHECK_NEAR(s.yaw, 10.0f * SF_PI * 0.065f / 60.0f / 0.14f, 1e-3f);
  CHECK((s.flags & SF_FLAG_RATE_ODO) != 0u);
}

static void test_no_rate(void)
{
  SfState s;
  SfInput in;
  memset(&in, 0, sizeof in);
  sf_init(&s, NULL, NULL);
  s.yaw = 0.7f;
  sf_step(&s, &in);
  CHECK_NEAR(s.yaw, 0.7f, 1e-6f);
  CHECK((s.flags & SF_FLAG_NO_RATE) != 0u);
  CHECK((s.flags & SF_FLAG_RATE_ODO) == 0u);
}

static void test_long_gyro_only(void)
{
  SfState s;
  SfInput in = gyro_input(0.5f);
  int i;
  int ok = 1;
  sf_init(&s, NULL, NULL);
  for (i = 0; i < 30000; i++) {
    sf_step(&s, &in);
    if (!(s.yaw > -SF_PI && s.yaw <= SF_PI)) ok = 0;
  }
  CHECK(ok);
}

static void test_outputs(void)
{
  SfState s;
  sf_init(&s, NULL, NULL);
  s.yaw = SF_PI;
  CHECK(sf_yaw_cdeg(&s) == 18000);
  s.yaw = 0.5f * SF_PI;
  CHECK(sf_yaw_cdeg(&s) == 9000);
  s.rate = 0.1234f;
  CHECK(sf_yaw_rate_mrad_s(&s) == 123);
  s.rate = 100.0f;
  CHECK(sf_yaw_rate_mrad_s(&s) == 32767);
  s.rate = -100.0f;
  CHECK(sf_yaw_rate_mrad_s(&s) == -32768);
}

int main(void)
{
  test_wrap();
  test_gyro_integration();
  test_wrap_crossing();
  test_odo_fallback();
  test_no_rate();
  test_long_gyro_only();
  test_outputs();
  if (failures == 0) printf("ALL PASS\n");
  return failures == 0 ? 0 : 1;
}
