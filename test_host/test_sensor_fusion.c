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

/* Campo magnetico misurato nel corpo: m_b = R^T * (B_h, 0, B_v), R = Rz(psi)*Ry(theta)*Rx(phi). */
static void make_mag(float psi, float phi, float theta, float bh, float bv, float out[3])
{
  float cz = cosf(psi), sz = sinf(psi);
  float cy = cosf(theta), sy = sinf(theta);
  float cx = cosf(phi), sx = sinf(phi);
  float rz[3][3] = {{cz, -sz, 0.0f}, {sz, cz, 0.0f}, {0.0f, 0.0f, 1.0f}};
  float ry[3][3] = {{cy, 0.0f, sy}, {0.0f, 1.0f, 0.0f}, {-sy, 0.0f, cy}};
  float rx[3][3] = {{1.0f, 0.0f, 0.0f}, {0.0f, cx, -sx}, {0.0f, sx, cx}};
  float t[3][3], r[3][3];
  float w[3];
  int i, j, k;
  w[0] = bh; w[1] = 0.0f; w[2] = bv;
  for (i = 0; i < 3; i++)
    for (j = 0; j < 3; j++) {
      t[i][j] = 0.0f;
      for (k = 0; k < 3; k++) t[i][j] += rz[i][k] * ry[k][j];
    }
  for (i = 0; i < 3; i++)
    for (j = 0; j < 3; j++) {
      r[i][j] = 0.0f;
      for (k = 0; k < 3; k++) r[i][j] += t[i][k] * rx[k][j];
    }
  for (i = 0; i < 3; i++) {
    out[i] = 0.0f;
    for (k = 0; k < 3; k++) out[i] += r[k][i] * w[k];
  }
}

/* Accelerometro da fermo: ax = -sin(theta), ay = sin(phi)*cos(theta). */
static void make_acc(float phi, float theta, float *ax, float *ay)
{
  *ax = -sinf(theta);
  *ay = sinf(phi) * cosf(theta);
}

/* Errore di heading in gradi, con differenza riportata in (-pi, pi]. */
static float heading_err_deg(float got, float want)
{
  return fabsf(sf_wrap_pi(got - want)) * 180.0f / SF_PI;
}

static void test_heading_flat(void)
{
  static const float psi_deg[] = {0.0f, 45.0f, 90.0f, 179.0f, -90.0f};
  int i;
  for (i = 0; i < 5; i++) {
    float psi = psi_deg[i] * SF_PI / 180.0f;
    float m[3], ax, ay;
    make_mag(psi, 0.0f, 0.0f, 230.0f, -400.0f, m);
    make_acc(0.0f, 0.0f, &ax, &ay);
    CHECK(heading_err_deg(sf_mag_heading(m, ax, ay, 1u), psi) < 0.1f);
  }
}

static void test_heading_tilt(void)
{
  float psi = 60.0f * SF_PI / 180.0f;
  float phi = -8.0f * SF_PI / 180.0f;
  float theta = 10.0f * SF_PI / 180.0f;
  float m[3], ax, ay;
  make_mag(psi, phi, theta, 230.0f, -400.0f, m);
  make_acc(phi, theta, &ax, &ay);
  CHECK(heading_err_deg(sf_mag_heading(m, ax, ay, 1u), psi) < 0.5f);
  CHECK(heading_err_deg(sf_mag_heading(m, ax, ay, 0u), psi) > 5.0f);
}

static void test_heading_acc_saturated(void)
{
  float m[3];
  make_mag(0.3f, 0.0f, 0.0f, 230.0f, -400.0f, m);
  CHECK(isfinite(sf_mag_heading(m, 1.5f, -1.3f, 1u)));
  CHECK(isfinite(sf_mag_heading(m, NAN, NAN, 1u)));
}

static void test_apply_cal(void)
{
  SfMagCal cal = {{100.0f, -50.0f, 0.0f}, {1.0f, 1.2f, 1.0f}};
  float in[3] = {300.0f, 50.0f, -20.0f};
  float out[3];
  sf_apply_cal(&cal, in, out);
  CHECK_NEAR(out[0], 200.0f, 1e-4f);
  CHECK_NEAR(out[1], 120.0f, 1e-4f);
  CHECK_NEAR(out[2], -20.0f, 1e-4f);
}

/* Ingresso da fermo con campo magnetico valido a heading psi, piano. */
static SfInput still_mag_input(float gz, float psi, uint8_t odo_ok)
{
  SfInput in = gyro_input(gz);
  make_mag(psi, 0.0f, 0.0f, 230.0f, -400.0f, in.mag_mg);
  in.mag_ok = 1u;
  in.acc_ok = 1u;
  in.odo_ok = odo_ok;
  return in;
}

static void test_init_snap(void)
{
  SfState s;
  SfInput in = still_mag_input(0.0f, 120.0f * SF_PI / 180.0f, 0u);
  sf_init(&s, NULL, NULL);
  sf_step(&s, &in);
  CHECK(s.initialized == 1u);
  CHECK_NEAR(s.yaw * 180.0f / SF_PI, 120.0f, 0.5f);
  CHECK((s.flags & SF_FLAG_MAG_USED) != 0u);
}

static void test_nonfinite_gz_does_not_poison(void)
{
  SfState s;
  SfInput in = still_mag_input(0.0f, 70.0f * SF_PI / 180.0f, 0u);
  SfInput bad = in;
  int i;
  sf_init(&s, NULL, NULL);
  sf_step(&s, &in); /* snap */
  bad.gz_rad_s = NAN;
  bad.mag_ok = 0u;
  sf_step(&s, &bad);
  for (i = 0; i < 500; i++) sf_step(&s, &in);
  CHECK(isfinite(s.yaw));
  CHECK(isfinite(s.bias));
  CHECK_NEAR(s.yaw * 180.0f / SF_PI, 70.0f, 1.0f);
}

static void test_nonfinite_rpm_does_not_poison(void)
{
  SfState s;
  SfInput in;
  memset(&in, 0, sizeof in);
  in.odo_ok = 1u;
  in.rpm_l = INFINITY;
  in.rpm_r = 0.0f;
  sf_init(&s, NULL, NULL);
  sf_step(&s, &in);
  CHECK(isfinite(s.yaw));
  CHECK(isfinite(s.rate));
  CHECK((s.flags & SF_FLAG_NO_RATE) != 0u);
}

static void test_nonfinite_acc_treated_as_not_ok(void)
{
  SfState s;
  SfInput in = still_mag_input(0.0f, 70.0f * SF_PI / 180.0f, 0u);
  in.ax_g = NAN;
  sf_init(&s, NULL, NULL);
  sf_step(&s, &in);
  CHECK_NEAR(s.yaw * 180.0f / SF_PI, 70.0f, 0.5f);
}

static void test_init_snap_wraps(void)
{
  SfState s;
  SfInput in = still_mag_input(0.0f, SF_PI, 0u);
  sf_init(&s, NULL, NULL);
  sf_step(&s, &in);
  CHECK(s.yaw > -SF_PI && s.yaw <= SF_PI);
}

static void test_bias_converges(void)
{
  SfState s;
  float gz = 0.5f * SF_PI / 180.0f;
  SfInput in = still_mag_input(gz, 70.0f * SF_PI / 180.0f, 0u);
  int i;
  sf_init(&s, NULL, NULL);
  for (i = 0; i < 3000; i++) sf_step(&s, &in);
  CHECK_NEAR(s.yaw * 180.0f / SF_PI, 70.0f, 1.0f);
  CHECK_NEAR(s.bias * 180.0f / SF_PI, 0.5f, 0.05f);
}

static void test_still_bias(void)
{
  SfState s;
  float gz = 0.5f * SF_PI / 180.0f;
  SfInput in = gyro_input(gz);
  int i;
  in.odo_ok = 1u;
  sf_init(&s, NULL, NULL);
  for (i = 0; i < 1000; i++) sf_step(&s, &in);
  CHECK_NEAR(s.bias * 180.0f / SF_PI, 0.5f, 0.05f);
}

static void test_still_ignores_real_turn(void)
{
  SfState s;
  SfInput in = gyro_input(0.3f);
  int i;
  in.odo_ok = 1u;
  sf_init(&s, NULL, NULL);
  for (i = 0; i < 250; i++) sf_step(&s, &in);
  CHECK(s.bias == 0.0f);
}

static void test_mag_out_of_range(void)
{
  SfState s;
  SfInput in = still_mag_input(0.1f, 30.0f * SF_PI / 180.0f, 0u);
  float n = sqrtf(in.mag_mg[0] * in.mag_mg[0] + in.mag_mg[1] * in.mag_mg[1] +
                  in.mag_mg[2] * in.mag_mg[2]);
  int i;
  for (i = 0; i < 3; i++) in.mag_mg[i] *= 900.0f / n;
  sf_init(&s, NULL, NULL);
  sf_step(&s, &in);
  CHECK((s.flags & SF_FLAG_MAG_REJECTED) != 0u);
  CHECK((s.flags & SF_FLAG_MAG_USED) == 0u);
  CHECK(s.initialized == 0u);
  for (i = 0; i < 49; i++) sf_step(&s, &in);
  CHECK_NEAR(s.yaw, 0.1f, 1e-4f);
}

static void test_mag_zero(void)
{
  SfState s;
  SfInput in = gyro_input(0.0f);
  in.mag_ok = 1u;
  in.acc_ok = 1u;
  sf_init(&s, NULL, NULL);
  sf_step(&s, &in);
  CHECK((s.flags & SF_FLAG_MAG_REJECTED) != 0u);
  CHECK(isfinite(s.yaw));
}

static void test_incoherent_after_300ms(void)
{
  SfState s;
  SfInput in = gyro_input(0.5f);
  int i;
  in.odo_ok = 1u; /* rpm a 0: odometria dice "fermo", il gyro dice 0.5 rad/s */
  sf_init(&s, NULL, NULL);
  for (i = 1; i <= 14; i++) sf_step(&s, &in);
  CHECK((s.flags & SF_FLAG_INCOHERENT) == 0u);
  sf_step(&s, &in);
  CHECK((s.flags & SF_FLAG_INCOHERENT) != 0u);
}

static void test_coherent_turn(void)
{
  SfState s;
  SfInput in;
  int i, ok = 1;
  memset(&in, 0, sizeof in);
  in.rpm_r = 20.0f;
  in.rpm_l = -20.0f;
  in.odo_ok = 1u;
  in.gyro_ok = 1u;
  in.gz_rad_s = (2.0f * 20.0f * SF_PI * 0.065f / 60.0f) / 0.14f;
  sf_init(&s, NULL, NULL);
  for (i = 0; i < 100; i++) {
    sf_step(&s, &in);
    if ((s.flags & SF_FLAG_INCOHERENT) != 0u) ok = 0;
  }
  CHECK(ok);
}

static void test_incoherence_resets(void)
{
  SfState s;
  SfInput in = gyro_input(0.5f);
  int i;
  in.odo_ok = 1u;
  sf_init(&s, NULL, NULL);
  for (i = 0; i < 20; i++) sf_step(&s, &in);
  CHECK((s.flags & SF_FLAG_INCOHERENT) != 0u);
  in.odo_ok = 0u; /* odometria non valida: contatore a zero */
  sf_step(&s, &in);
  CHECK((s.flags & SF_FLAG_INCOHERENT) == 0u);
  CHECK(s.incoh_count == 0u);
}

/* Campione grezzo: campo vero (B_h 230, B_v -400) con guadagno e offset del sensore. */
static void raw_sample(float psi, float raw[3])
{
  static const float off[3] = {80.0f, -120.0f, 30.0f};
  static const float gain[3] = {1.0f, 1.15f, 1.0f};
  float t[3];
  int i;
  make_mag(psi, 0.0f, 0.0f, 230.0f, -400.0f, t);
  for (i = 0; i < 3; i++) raw[i] = t[i] * gain[i] + off[i];
}

static void test_cal_recovers_offset(void)
{
  SfMagCalCollector c;
  SfMagCal cal;
  float raw[3], a[3], b[3];
  int k;
  sf_cal_start(&c);
  for (k = 0; k < 100; k++) {
    raw_sample(k * 2.0f * SF_PI / 100.0f, raw);
    sf_cal_add(&c, raw);
  }
  CHECK(sf_cal_finish(&c, &cal) == 1);
  CHECK_NEAR(cal.off[0], 80.0f, 2.0f);
  CHECK_NEAR(cal.off[1], -120.0f, 2.0f);
  CHECK_NEAR(cal.off[2], 0.0f, 1e-6f);
  CHECK_NEAR(cal.scale[2], 1.0f, 1e-6f);
  raw_sample(0.0f, raw);
  sf_apply_cal(&cal, raw, a);
  raw_sample(0.5f * SF_PI, raw);
  sf_apply_cal(&cal, raw, b);
  /* a: nord, il raggio e' su x; b: ovest, il raggio e' su y */
  CHECK(fabsf(fabsf(a[0]) - fabsf(b[1])) < 0.01f * fabsf(a[0]));
}

static void test_cal_partial_turn(void)
{
  SfMagCalCollector c;
  SfMagCal cal;
  float raw[3];
  int k;
  memset(&cal, 0, sizeof cal);
  cal.scale[0] = 7.0f;
  sf_cal_start(&c);
  for (k = 0; k < 100; k++) {
    raw_sample(k * 0.5f * SF_PI / 100.0f, raw);
    sf_cal_add(&c, raw);
  }
  CHECK(sf_cal_finish(&c, &cal) == 0);
  CHECK_NEAR(cal.scale[0], 7.0f, 1e-6f); /* out intatto */
}

static void test_cal_few_samples_and_nonfinite(void)
{
  SfMagCalCollector c;
  SfMagCal cal;
  float raw[3], bad[3];
  int k;
  sf_cal_start(&c);
  for (k = 0; k < 40; k++) { /* giro completo ma solo 40 campioni */
    raw_sample(k * 2.0f * SF_PI / 40.0f, raw);
    sf_cal_add(&c, raw);
  }
  CHECK(sf_cal_finish(&c, &cal) == 0);
  bad[0] = NAN; bad[1] = 1e6f; bad[2] = 0.0f;
  sf_cal_add(&c, bad);
  CHECK(c.n == 40u); /* campione non finito ignorato */
  CHECK(c.max[1] < 1e5f);
}

static void test_cal_ignores_failed_read(void)
{
  SfMagCalCollector c;
  SfMagCal cal;
  float t[3], raw[3];
  static const float zero[3] = {0.0f, 0.0f, 0.0f};
  int k;
  sf_cal_start(&c);
  for (k = 0; k < 100; k++) {
    make_mag(k * 2.0f * SF_PI / 100.0f, 0.0f, 0.0f, 230.0f, -400.0f, t);
    raw[0] = t[0] + 400.0f; raw[1] = t[1]; raw[2] = t[2];
    sf_cal_add(&c, raw);
    if (k == 50) sf_cal_add(&c, zero);
  }
  CHECK(c.n == 100u);
  CHECK(sf_cal_finish(&c, &cal) == 1);
  CHECK_NEAR(cal.off[0], 400.0f, 2.0f);
}

/* Generatore pseudo-casuale fisso (LCG): uniforme in [-1, 1). */
static uint32_t lcg_state = 12345u;

static float rnd_pm1(void)
{
  lcg_state = lcg_state * 1664525u + 1013904223u;
  return (float)(lcg_state >> 8) / 8388608.0f - 1.0f; /* 24 bit -> [-1, 1) */
}

/* Magnetometro grezzo con guadagno, offset e rumore +-10 mG per asse. */
static void raw_noisy(float psi, float raw[3])
{
  int i;
  raw_sample(psi, raw);
  for (i = 0; i < 3; i++) raw[i] += 10.0f * rnd_pm1();
}

#define ARC_OMEGA 0.8f /* rad/s, antiorario */

/*
 * Collaudo ARC-02 simulato: giro di 360 gradi, errore di heading <= 10 gradi.
 * Nota (da discutere in team): nel messaggio CAN 0x051 gz e' un int16 in mdps e
 * satura a 32.8 gradi/s (0.57 rad/s), sotto gli 0.8 rad/s usati qui. Il modulo
 * lavora in float e non ne risente, ma il formato del messaggio va deciso.
 */
static void test_arc02_rotation(void)
{
  SfMagCalCollector col;
  SfMagCal cal;
  SfState s;
  SfInput in;
  float raw[3], psi, max_err = 0.0f, err = 0.0f;
  const float bias = 0.5f * SF_PI / 180.0f;
  const float rpm_turn = (ARC_OMEGA * 0.14f / 2.0f) * 60.0f / (SF_PI * 0.065f);
  const int n_turn = (int)(2.0f * SF_PI / (ARC_OMEGA * SF_DT_S) + 0.5f);
  int k, ok_cal;

  /* 1) calibrazione: un giro completo di campioni grezzi con rumore */
  sf_cal_start(&col);
  for (k = 0; k < n_turn; k++) {
    raw_noisy(k * ARC_OMEGA * SF_DT_S, raw);
    sf_cal_add(&col, raw);
  }
  ok_cal = sf_cal_finish(&col, &cal);
  CHECK(ok_cal == 1);

  /* 2) init a 20 gradi e 10 s fermo; 3) giro a +0.8 rad/s; 4) 5 s fermo */
  sf_init(&s, NULL, &cal);
  psi = 20.0f * SF_PI / 180.0f;
  memset(&in, 0, sizeof in);
  in.gyro_ok = 1u; in.acc_ok = 1u; in.mag_ok = 1u; in.odo_ok = 1u;
  for (k = 0; k < 500 + n_turn + 250; k++) {
    float omega = (k >= 500 && k < 500 + n_turn) ? ARC_OMEGA : 0.0f;
    psi = sf_wrap_pi(psi + omega * SF_DT_S);
    raw_noisy(psi, raw);
    memcpy(in.mag_mg, raw, sizeof raw);
    in.gz_rad_s = 1.03f * omega + bias + 0.01f * rnd_pm1(); /* scala del gyro +3% */
    in.ax_g = 0.0f; in.ay_g = 0.0f;
    in.rpm_r = rpm_turn * (omega / ARC_OMEGA);
    in.rpm_l = -in.rpm_r;
    sf_step(&s, &in);
    err = fabsf(sf_wrap_pi(s.yaw - psi)) * 180.0f / SF_PI;
    if (err > max_err) max_err = err;
  }
  printf("ARC-02: errore massimo %.2f gradi, finale %.2f gradi\n", max_err, err);
  CHECK(max_err <= 10.0f);
  CHECK(err <= 2.0f);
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
  test_heading_flat();
  test_heading_tilt();
  test_heading_acc_saturated();
  test_apply_cal();
  test_init_snap();
  test_init_snap_wraps();
  test_nonfinite_gz_does_not_poison();
  test_nonfinite_rpm_does_not_poison();
  test_nonfinite_acc_treated_as_not_ok();
  test_bias_converges();
  test_still_bias();
  test_still_ignores_real_turn();
  test_mag_out_of_range();
  test_mag_zero();
  test_incoherent_after_300ms();
  test_coherent_turn();
  test_incoherence_resets();
  test_cal_recovers_offset();
  test_cal_partial_turn();
  test_cal_few_samples_and_nonfinite();
  test_cal_ignores_failed_read();
  test_arc02_rotation();
  if (failures == 0) printf("ALL PASS\n");
  return failures == 0 ? 0 : 1;
}
