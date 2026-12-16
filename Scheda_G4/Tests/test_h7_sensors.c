/**
 * @file    test_h7_sensors.c
 * @brief   Test sul PC di IMU (LSM6DSV16BX), magnetometro (LIS2MDL) e del
 *          modulo Live Watch robokit_sensors_test.c con stub I2C/BSP.
 *
 * Compilazione manuale (dalla radice del repo):
 *   gcc -std=c99 -Wall -Wextra -Werror \
 *       -IScheda_G4/Tests/stub_h7_sensors -IScheda_H7/Inc \
 *       Scheda_G4/Tests/test_h7_sensors.c \
 *       Scheda_H7/Src/robokit_imu.c \
 *       Scheda_H7/Src/robokit_accel.c \
 *       Scheda_H7/Src/robokit_gyro.c \
 *       Scheda_H7/Src/robokit_mag.c \
 *       Scheda_H7/Src/robokit_sensors_test.c \
 *       -lm -o test_h7_sensors
 */
#include <stdio.h>
#include <string.h>
#include <math.h>
#include <stdint.h>
#include <stddef.h>
#include "robokit_sensors_test.h"
#include "custom_bus.h"

/* ---------------- Stato dei sensori finti (stub) ---------------- */
typedef struct
{
  uint8_t  imu_present_h;   /* 1 se LSM6DSV16BX risponde su 0xD7 (7-bit 0x6B) */
  uint8_t  imu_present_l;   /* 1 se LSM6DSV16BX risponde su 0xD5 (7-bit 0x6A) */
  uint8_t  mag_present;     /* 1 se LIS2MDL risponde su 7-bit 0x1E */
  uint8_t  imu_who_am_i;

  uint32_t imu_init_calls;
  uint8_t  acc_enabled;
  uint8_t  gyro_enabled;
  uint8_t  mag_enabled;

  float    acc_odr;
  int32_t  acc_fs;
  float    gyro_odr;
  int32_t  gyro_fs;
  float    mag_odr;

  uint8_t  acc_drdy;
  uint8_t  gyro_drdy;
  uint8_t  mag_drdy;

  uint8_t  acc_fail;
  uint8_t  gyro_fail;
  uint8_t  mag_fail;
  uint8_t  mag_init_fail;

  LSM6DSV16BX_Axes_t            acc_mg;
  LSM6DSV16BX_AxesRaw_t         acc_raw;
  LSM6DSV16BX_Axes_t            gyro_mdps;
  LSM6DSV16BX_AxesRaw_t         gyro_raw;
  CUSTOM_MOTION_SENSOR_Axes_t   mag_mgauss;
  CUSTOM_MOTION_SENSOR_AxesRaw_t mag_raw;
} FakeSensors;

static FakeSensors fake;
static int32_t     fake_tick = 0;
static int         fails = 0;

/* ---------------- Implementazione stub BSP / I2C1 ---------------- */
int32_t BSP_I2C1_Init(void)   { return BSP_ERROR_NONE; }
int32_t BSP_I2C1_DeInit(void) { return BSP_ERROR_NONE; }

int32_t BSP_I2C1_IsReady(uint16_t DevAddr, uint32_t Trials)
{
  uint8_t addr7 = (uint8_t)(DevAddr >> 1);
  (void)Trials;
  if ((addr7 == 0x1Eu) && (fake.mag_present != 0u))   return BSP_ERROR_NONE;
  if ((addr7 == 0x6Bu) && (fake.imu_present_h != 0u)) return BSP_ERROR_NONE;
  if ((addr7 == 0x6Au) && (fake.imu_present_l != 0u)) return BSP_ERROR_NONE;
  return BSP_ERROR_BUSY;
}

int32_t BSP_I2C1_WriteReg(uint16_t DevAddr, uint16_t Reg, uint8_t *pData, uint16_t Length)
{
  (void)DevAddr; (void)Reg; (void)pData; (void)Length;
  return BSP_ERROR_NONE;
}

int32_t BSP_I2C1_ReadReg(uint16_t DevAddr, uint16_t Reg, uint8_t *pData, uint16_t Length)
{
  (void)DevAddr; (void)Reg; (void)pData; (void)Length;
  return BSP_ERROR_NONE;
}

int32_t BSP_GetTick(void)        { return fake_tick; }
void    HAL_Delay(uint32_t ms)   { fake_tick += (int32_t)ms; }

/* ---------------- Implementazione stub LSM6DSV16BX ---------------- */
static int imu_addr_present(uint8_t addr)
{
  if ((addr == LSM6DSV16BX_I2C_ADD_H) && (fake.imu_present_h != 0u)) return 1;
  if ((addr == LSM6DSV16BX_I2C_ADD_L) && (fake.imu_present_l != 0u)) return 1;
  return 0;
}

int32_t LSM6DSV16BX_RegisterBusIO(LSM6DSV16BX_Object_t *pObj, LSM6DSV16BX_IO_t *pIO)
{
  if ((pObj == NULL) || (pIO == NULL)) return LSM6DSV16BX_ERROR;
  pObj->IO = *pIO;
  return (pObj->IO.Init() == BSP_ERROR_NONE) ? LSM6DSV16BX_OK : LSM6DSV16BX_ERROR;
}

int32_t LSM6DSV16BX_Set_Mem_Bank(LSM6DSV16BX_Object_t *pObj, uint8_t Val)
{
  (void)Val;
  return ((pObj != NULL) && imu_addr_present(pObj->IO.Address)) ? LSM6DSV16BX_OK : LSM6DSV16BX_ERROR;
}

int32_t LSM6DSV16BX_ReadID(LSM6DSV16BX_Object_t *pObj, uint8_t *Id)
{
  if ((pObj == NULL) || (Id == NULL) || !imu_addr_present(pObj->IO.Address)) return LSM6DSV16BX_ERROR;
  *Id = fake.imu_who_am_i;
  return LSM6DSV16BX_OK;
}

int32_t LSM6DSV16BX_Init(LSM6DSV16BX_Object_t *pObj)
{
  if (pObj == NULL) return LSM6DSV16BX_ERROR;
  pObj->is_initialized = 1u;
  fake.imu_init_calls++;
  return LSM6DSV16BX_OK;
}

int32_t LSM6DSV16BX_ACC_Enable(LSM6DSV16BX_Object_t *pObj)
{
  if (pObj == NULL) return LSM6DSV16BX_ERROR;
  pObj->acc_is_enabled = 1u;
  fake.acc_enabled = 1u;
  return LSM6DSV16BX_OK;
}

int32_t LSM6DSV16BX_ACC_Disable(LSM6DSV16BX_Object_t *pObj)
{
  if (pObj == NULL) return LSM6DSV16BX_ERROR;
  pObj->acc_is_enabled = 0u;
  fake.acc_enabled = 0u;
  return LSM6DSV16BX_OK;
}

int32_t LSM6DSV16BX_ACC_SetOutputDataRate(LSM6DSV16BX_Object_t *pObj, float Odr)
{
  (void)pObj;
  fake.acc_odr = Odr;
  return LSM6DSV16BX_OK;
}

int32_t LSM6DSV16BX_ACC_SetFullScale(LSM6DSV16BX_Object_t *pObj, int32_t FullScale)
{
  (void)pObj;
  fake.acc_fs = FullScale;
  return LSM6DSV16BX_OK;
}

int32_t LSM6DSV16BX_ACC_Get_DRDY_Status(LSM6DSV16BX_Object_t *pObj, uint8_t *Status)
{
  (void)pObj;
  if (fake.acc_fail != 0u) return LSM6DSV16BX_ERROR;
  *Status = fake.acc_drdy;
  return LSM6DSV16BX_OK;
}

int32_t LSM6DSV16BX_ACC_GetAxes(LSM6DSV16BX_Object_t *pObj, LSM6DSV16BX_Axes_t *Acceleration)
{
  (void)pObj;
  if (fake.acc_fail != 0u) return LSM6DSV16BX_ERROR;
  *Acceleration = fake.acc_mg;
  return LSM6DSV16BX_OK;
}

int32_t LSM6DSV16BX_ACC_GetAxesRaw(LSM6DSV16BX_Object_t *pObj, LSM6DSV16BX_AxesRaw_t *Value)
{
  (void)pObj;
  if (fake.acc_fail != 0u) return LSM6DSV16BX_ERROR;
  *Value = fake.acc_raw;
  return LSM6DSV16BX_OK;
}

int32_t LSM6DSV16BX_GYRO_Enable(LSM6DSV16BX_Object_t *pObj)
{
  if (pObj == NULL) return LSM6DSV16BX_ERROR;
  pObj->gyro_is_enabled = 1u;
  fake.gyro_enabled = 1u;
  return LSM6DSV16BX_OK;
}

int32_t LSM6DSV16BX_GYRO_Disable(LSM6DSV16BX_Object_t *pObj)
{
  if (pObj == NULL) return LSM6DSV16BX_ERROR;
  pObj->gyro_is_enabled = 0u;
  fake.gyro_enabled = 0u;
  return LSM6DSV16BX_OK;
}

int32_t LSM6DSV16BX_GYRO_SetOutputDataRate(LSM6DSV16BX_Object_t *pObj, float Odr)
{
  (void)pObj;
  fake.gyro_odr = Odr;
  return LSM6DSV16BX_OK;
}

int32_t LSM6DSV16BX_GYRO_SetFullScale(LSM6DSV16BX_Object_t *pObj, int32_t FullScale)
{
  (void)pObj;
  fake.gyro_fs = FullScale;
  return LSM6DSV16BX_OK;
}

int32_t LSM6DSV16BX_GYRO_Get_DRDY_Status(LSM6DSV16BX_Object_t *pObj, uint8_t *Status)
{
  (void)pObj;
  if (fake.gyro_fail != 0u) return LSM6DSV16BX_ERROR;
  *Status = fake.gyro_drdy;
  return LSM6DSV16BX_OK;
}

int32_t LSM6DSV16BX_GYRO_GetAxes(LSM6DSV16BX_Object_t *pObj, LSM6DSV16BX_Axes_t *AngularRate)
{
  (void)pObj;
  if (fake.gyro_fail != 0u) return LSM6DSV16BX_ERROR;
  *AngularRate = fake.gyro_mdps;
  return LSM6DSV16BX_OK;
}

int32_t LSM6DSV16BX_GYRO_GetAxesRaw(LSM6DSV16BX_Object_t *pObj, LSM6DSV16BX_AxesRaw_t *Value)
{
  (void)pObj;
  if (fake.gyro_fail != 0u) return LSM6DSV16BX_ERROR;
  *Value = fake.gyro_raw;
  return LSM6DSV16BX_OK;
}

/* ---------------- Implementazione stub LIS2MDL (CUSTOM_MOTION_SENSOR) ---------------- */
int32_t CUSTOM_MOTION_SENSOR_Init(uint32_t Instance, uint32_t Functions)
{
  if ((Instance != CUSTOM_LIS2MDL_0) || (Functions != MOTION_MAGNETO)) return BSP_ERROR_WRONG_PARAM;
  if ((fake.mag_present == 0u) || (fake.mag_init_fail != 0u)) return BSP_ERROR_NO_INIT;
  fake.mag_enabled = 1u;
  return BSP_ERROR_NONE;
}

int32_t CUSTOM_MOTION_SENSOR_Enable(uint32_t Instance, uint32_t Function)
{
  if ((Instance != CUSTOM_LIS2MDL_0) || (Function != MOTION_MAGNETO)) return BSP_ERROR_WRONG_PARAM;
  fake.mag_enabled = 1u;
  return BSP_ERROR_NONE;
}

int32_t CUSTOM_MOTION_SENSOR_Disable(uint32_t Instance, uint32_t Function)
{
  if ((Instance != CUSTOM_LIS2MDL_0) || (Function != MOTION_MAGNETO)) return BSP_ERROR_WRONG_PARAM;
  fake.mag_enabled = 0u;
  return BSP_ERROR_NONE;
}

int32_t CUSTOM_MOTION_SENSOR_SetOutputDataRate(uint32_t Instance, uint32_t Function, float_t Odr)
{
  if ((Instance != CUSTOM_LIS2MDL_0) || (Function != MOTION_MAGNETO)) return BSP_ERROR_WRONG_PARAM;
  fake.mag_odr = (float)Odr;
  return BSP_ERROR_NONE;
}

int32_t CUSTOM_MOTION_SENSOR_Get_DRDY_Status(uint32_t Instance, uint32_t Function, uint8_t *Status)
{
  if ((Instance != CUSTOM_LIS2MDL_0) || (Function != MOTION_MAGNETO)) return BSP_ERROR_WRONG_PARAM;
  if (fake.mag_fail != 0u) return BSP_ERROR_COMPONENT_FAILURE;
  *Status = fake.mag_drdy;
  return BSP_ERROR_NONE;
}

int32_t CUSTOM_MOTION_SENSOR_GetAxes(uint32_t Instance, uint32_t Function, CUSTOM_MOTION_SENSOR_Axes_t *Axes)
{
  if ((Instance != CUSTOM_LIS2MDL_0) || (Function != MOTION_MAGNETO)) return BSP_ERROR_WRONG_PARAM;
  if (fake.mag_fail != 0u) return BSP_ERROR_COMPONENT_FAILURE;
  *Axes = fake.mag_mgauss;
  return BSP_ERROR_NONE;
}

int32_t CUSTOM_MOTION_SENSOR_GetAxesRaw(uint32_t Instance, uint32_t Function, CUSTOM_MOTION_SENSOR_AxesRaw_t *Axes)
{
  if ((Instance != CUSTOM_LIS2MDL_0) || (Function != MOTION_MAGNETO)) return BSP_ERROR_WRONG_PARAM;
  if (fake.mag_fail != 0u) return BSP_ERROR_COMPONENT_FAILURE;
  *Axes = fake.mag_raw;
  return BSP_ERROR_NONE;
}

/* ---------------- Helper di controllo ---------------- */
#define CHECK(c) do { if (!(c)) { printf("FALLITO riga %d: %s\n", __LINE__, #c); fails++; } } while (0)

static int nearf(float a, float b, float tol)
{
  return fabsf(a - b) <= tol;
}

int main(void)
{
  Robokit_AccelAxes_t  acc_mg;
  Robokit_AccelAxesF_t acc_mps2;
  Robokit_AccelRaw_t   acc_raw;
  Robokit_GyroAxes_t   gyro_mdps;
  Robokit_GyroAxesF_t  gyro_dps;
  Robokit_GyroRaw_t    gyro_raw;
  Robokit_ImuBody_t    body;
  Robokit_MagAxes_t    mag_mg;
  Robokit_MagAxesF_t   mag_uT;
  Robokit_MagRaw_t     mag_raw;
  uint8_t              drdy;
  float                roll = 0.0f, pitch = 0.0f;
  uint32_t             t;

  fake.imu_who_am_i = LSM6DSV16BX_ID;
  fake.acc_drdy     = 1u;
  fake.gyro_drdy    = 1u;
  fake.mag_drdy     = 1u;

  /* 1. Prima dell'init: NO_INIT e controlli su NULL */
  CHECK(Robokit_Imu_IsReady() == 0u);
  CHECK(Robokit_Imu_GetAddress() == 0u);
  CHECK(Robokit_Imu_Dev() == NULL);
  CHECK(Robokit_Accel_Read_mg(&acc_mg) == BSP_ERROR_NO_INIT);
  CHECK(Robokit_Gyro_Read_mdps(&gyro_mdps) == BSP_ERROR_NO_INIT);
  CHECK(Robokit_Imu_ReadBody(&body) == BSP_ERROR_NO_INIT);
  CHECK(Robokit_Accel_Read_mg(NULL) == BSP_ERROR_WRONG_PARAM);
  CHECK(Robokit_Gyro_Read_mdps(NULL) == BSP_ERROR_WRONG_PARAM);
  CHECK(Robokit_Imu_ReadBody(NULL) == BSP_ERROR_WRONG_PARAM);
  CHECK(Robokit_Mag_Read_mgauss(NULL) == BSP_ERROR_WRONG_PARAM);

  /* 2. IMU assente su entrambi gli indirizzi -> UNKNOWN_COMPONENT */
  CHECK(Robokit_Imu_Begin() == BSP_ERROR_UNKNOWN_COMPONENT);
  CHECK(Robokit_Imu_IsReady() == 0u);
  CHECK(Robokit_Imu_GetAddress() == 0u);

  /* 3. Init parziale in Robokit_SensorsTest_Init: solo LIS2MDL presente su 0x1E
   *    Valore raw attorno all'offset hard-iron (-903, -207, +480) + (300, 0, 300) -> |B_cal| ~ 42.4 uT */
  fake.mag_present = 1u;
  fake.mag_mgauss.x = -603;
  fake.mag_mgauss.y = -207;
  fake.mag_mgauss.z = 780;
  Robokit_SensorsTest_Init();
  CHECK(g_h7_sensors.mag_ready == 1u);
  CHECK(g_h7_sensors.imu_ready == 0u);
  CHECK(g_h7_sensors.init_done == 0u);
  CHECK(g_h7_sensors.i2c1_found_count == 1u);
  CHECK(g_h7_sensors.i2c1_found_addr[0] == 0x1Eu);
  CHECK((g_h7_sensors.sanity_flags & H7_SNSR_FLAG_IMU_ERR) != 0u);
  CHECK((g_h7_sensors.sanity_flags & H7_SNSR_FLAG_MAG_ERR) == 0u);

  /* Primo step: arma il retry e legge comunque il magnetometro */
  Robokit_SensorsTest_Step(1000u);
  CHECK(g_h7_sensors.step_count == 1u);
  CHECK(g_h7_sensors.mag_ok == 1u);
  CHECK(g_h7_sensors.acc_ok == 0u);
  CHECK(g_h7_sensors.init_retries == 0u);
  CHECK((g_h7_sensors.sanity_flags & H7_SNSR_FLAG_IMU_ERR) != 0u);

  /* 4. Fallback indirizzo IMU (0xD7 NACK -> 0xD5 OK) e retry automatico dopo 500 ms */
  fake.imu_present_l = 1u;
  fake.acc_mg.x = 0;   fake.acc_mg.y = 0;    fake.acc_mg.z = 1000;
  fake.gyro_mdps.x = 0; fake.gyro_mdps.y = 0; fake.gyro_mdps.z = 0;

  Robokit_SensorsTest_Step(1400u); /* < 500 ms: non ritenta ancora */
  CHECK(g_h7_sensors.init_retries == 0u);
  CHECK(g_h7_sensors.imu_ready == 0u);

  Robokit_SensorsTest_Step(1500u); /* +500 ms: ritenta, trova 0xD5 (7-bit 0x6A) */
  CHECK(g_h7_sensors.init_retries == 1u);
  CHECK(g_h7_sensors.imu_ready == 1u);
  CHECK(g_h7_sensors.init_done == 1u);
  CHECK(g_h7_sensors.imu_addr == LSM6DSV16BX_I2C_ADD_L);
  CHECK(g_h7_sensors.acc_init_ret == BSP_ERROR_NONE);
  CHECK(g_h7_sensors.gyro_init_ret == BSP_ERROR_NONE);
  CHECK(g_h7_sensors.i2c1_found_count == 2u);
  CHECK(g_h7_sensors.i2c1_found_addr[0] == 0x1Eu);
  CHECK(g_h7_sensors.i2c1_found_addr[1] == 0x6Au);
  CHECK(g_h7_sensors.sanity_flags == 0u);

  /* 5. Idempotenza Robokit_Imu_Begin() */
  CHECK(fake.imu_init_calls == 1u);
  CHECK(Robokit_Imu_Begin() == BSP_ERROR_NONE);
  CHECK(fake.imu_init_calls == 1u);

  /* 6. Accelerometro: default/custom ODR+FS, letture e tilt */
  CHECK(nearf(fake.acc_odr, 120.0f, 0.1f));
  CHECK(fake.acc_fs == 2);
  CHECK(Robokit_Accel_Init(240.0f, 4) == BSP_ERROR_NONE);
  CHECK(nearf(fake.acc_odr, 240.0f, 0.1f));
  CHECK(fake.acc_fs == 4);

  fake.acc_mg.x = 0; fake.acc_mg.y = 0; fake.acc_mg.z = 1000;
  fake.acc_raw.x = 10; fake.acc_raw.y = -20; fake.acc_raw.z = 16384;
  CHECK(Robokit_Accel_Read_mps2(&acc_mps2) == BSP_ERROR_NONE);
  CHECK(nearf(acc_mps2.x, 0.0f, 1e-4f));
  CHECK(nearf(acc_mps2.y, 0.0f, 1e-4f));
  CHECK(nearf(acc_mps2.z, 9.80665f, 1e-4f));
  CHECK(Robokit_Accel_ReadRaw(&acc_raw) == BSP_ERROR_NONE);
  CHECK(acc_raw.x == 10 && acc_raw.y == -20 && acc_raw.z == 16384);
  CHECK(Robokit_Accel_IsDataReady(&drdy) == BSP_ERROR_NONE && drdy == 1u);
  CHECK(Robokit_Accel_Disable() == BSP_ERROR_NONE && fake.acc_enabled == 0u);
  CHECK(Robokit_Accel_Enable() == BSP_ERROR_NONE && fake.acc_enabled == 1u);

  /* Tilt statico: piano, roll +90, pitch +90, capovolto */
  acc_mg.x = 0; acc_mg.y = 0; acc_mg.z = 1000;
  CHECK(Robokit_Accel_GetTiltDeg(&acc_mg, &roll, &pitch) == BSP_ERROR_NONE);
  CHECK(nearf(roll, 0.0f, 0.1f) && nearf(pitch, 0.0f, 0.1f));

  acc_mg.x = 0; acc_mg.y = 1000; acc_mg.z = 0;
  CHECK(Robokit_Accel_GetTiltDeg(&acc_mg, &roll, &pitch) == BSP_ERROR_NONE);
  CHECK(nearf(roll, 90.0f, 0.1f) && nearf(pitch, 0.0f, 0.1f));

  acc_mg.x = -1000; acc_mg.y = 0; acc_mg.z = 0;
  CHECK(Robokit_Accel_GetTiltDeg(&acc_mg, &roll, &pitch) == BSP_ERROR_NONE);
  CHECK(nearf(pitch, 90.0f, 0.1f));

  acc_mg.x = 0; acc_mg.y = 0; acc_mg.z = -1000;
  CHECK(Robokit_Accel_GetTiltDeg(&acc_mg, &roll, &pitch) == BSP_ERROR_NONE);
  CHECK(nearf(fabsf(roll), 180.0f, 0.1f));

  /* 7. Giroscopio: default/custom ODR+FS, letture */
  CHECK(nearf(fake.gyro_odr, 120.0f, 0.1f));
  CHECK(fake.gyro_fs == 2000);
  CHECK(Robokit_Gyro_Init(60.0f, 500) == BSP_ERROR_NONE);
  CHECK(nearf(fake.gyro_odr, 60.0f, 0.1f));
  CHECK(fake.gyro_fs == 500);

  fake.gyro_mdps.x = 15000; fake.gyro_mdps.y = -30000; fake.gyro_mdps.z = 90000;
  fake.gyro_raw.x = 100; fake.gyro_raw.y = -200; fake.gyro_raw.z = 300;
  CHECK(Robokit_Gyro_Read_dps(&gyro_dps) == BSP_ERROR_NONE);
  CHECK(nearf(gyro_dps.x, 15.0f, 1e-4f));
  CHECK(nearf(gyro_dps.y, -30.0f, 1e-4f));
  CHECK(nearf(gyro_dps.z, 90.0f, 1e-4f));
  CHECK(Robokit_Gyro_ReadRaw(&gyro_raw) == BSP_ERROR_NONE);
  CHECK(gyro_raw.x == 100 && gyro_raw.y == -200 && gyro_raw.z == 300);
  CHECK(Robokit_Gyro_IsDataReady(&drdy) == BSP_ERROR_NONE && drdy == 1u);
  CHECK(Robokit_Gyro_Disable() == BSP_ERROR_NONE && fake.gyro_enabled == 0u);
  CHECK(Robokit_Gyro_Enable() == BSP_ERROR_NONE && fake.gyro_enabled == 1u);

  /* 8. IMU frame corpo: mappatura (-sx, -sy, +sz) verificata su STEVAL-ROBKIT1-1 */
  fake.acc_mg.x = 500; fake.acc_mg.y = -250; fake.acc_mg.z = 1000;   /* muso giu' -> sx > 0 => ax_g < 0 */
  fake.gyro_mdps.x = 1000; fake.gyro_mdps.y = -2000; fake.gyro_mdps.z = 1000;
  CHECK(Robokit_Imu_ReadBody(&body) == BSP_ERROR_NONE);
  CHECK(nearf(body.ax_g, -0.5f, 1e-4f));
  CHECK(nearf(body.ay_g,  0.25f, 1e-4f));
  CHECK(nearf(body.az_g,  1.0f, 1e-4f));
  CHECK(nearf(body.gx_rad_s, -0.01745329f, 1e-5f));
  CHECK(nearf(body.gy_rad_s,  0.03490659f, 1e-5f));
  CHECK(nearf(body.gz_rad_s,  0.01745329f, 1e-5f));

  /* 9. Magnetometro: ODR, letture uT/raw e heading [0, 360) */
  CHECK(nearf(fake.mag_odr, 100.0f, 0.1f));
  CHECK(Robokit_Mag_Init(50.0f) == BSP_ERROR_NONE);
  CHECK(nearf(fake.mag_odr, 50.0f, 0.1f));

  fake.mag_mgauss.x = 300; fake.mag_mgauss.y = 400; fake.mag_mgauss.z = 0;
  fake.mag_raw.x = 200; fake.mag_raw.y = 266; fake.mag_raw.z = 0;
  CHECK(Robokit_Mag_Read_uT(&mag_uT) == BSP_ERROR_NONE);
  CHECK(nearf(mag_uT.x, 30.0f, 1e-4f));
  CHECK(nearf(mag_uT.y, 40.0f, 1e-4f));
  CHECK(nearf(mag_uT.z,  0.0f, 1e-4f));
  CHECK(Robokit_Mag_ReadRaw(&mag_raw) == BSP_ERROR_NONE);
  CHECK(mag_raw.x == 200 && mag_raw.y == 266 && mag_raw.z == 0);
  CHECK(Robokit_Mag_IsDataReady(&drdy) == BSP_ERROR_NONE && drdy == 1u);
  CHECK(Robokit_Mag_Disable() == BSP_ERROR_NONE && fake.mag_enabled == 0u);
  CHECK(Robokit_Mag_Enable() == BSP_ERROR_NONE && fake.mag_enabled == 1u);

  mag_mg.x =  100; mag_mg.y =    0; mag_mg.z = 0; CHECK(nearf(Robokit_Mag_ComputeHeadingDeg(&mag_mg),   0.0f, 0.1f));
  mag_mg.x =    0; mag_mg.y =  100; mag_mg.z = 0; CHECK(nearf(Robokit_Mag_ComputeHeadingDeg(&mag_mg),  90.0f, 0.1f));
  mag_mg.x = -100; mag_mg.y =    0; mag_mg.z = 0; CHECK(nearf(Robokit_Mag_ComputeHeadingDeg(&mag_mg), 180.0f, 0.1f));
  mag_mg.x =    0; mag_mg.y = -100; mag_mg.z = 0; CHECK(nearf(Robokit_Mag_ComputeHeadingDeg(&mag_mg), 270.0f, 0.1f));
  CHECK(nearf(Robokit_Mag_ComputeHeadingDeg(NULL), 0.0f, 1e-5f));

  /* 10. Robokit_SensorsTest_Step: statico, CSV, calibrazione bias gyro, deadband, rotazione, allarmi */
  g_h7_sensors.cmd_reset_stats = 1u;
  fake.acc_mg.x = 0; fake.acc_mg.y = 0; fake.acc_mg.z = 1000;
  fake.gyro_mdps.x = 0; fake.gyro_mdps.y = 0; fake.gyro_mdps.z = 0;
  fake.mag_mgauss.x = -603; fake.mag_mgauss.y = -207; fake.mag_mgauss.z = 780; /* B_cal ~ (30, 0, 30) uT -> |B_cal| ~ 42.4 uT */

  Robokit_SensorsTest_Step(2000u);
  CHECK(g_h7_sensors.cmd_reset_stats == 0u);
  CHECK(g_h7_sensors.step_count == 1u);
  CHECK(g_h7_sensors.acc_ok == 1u && g_h7_sensors.gyro_ok == 1u && g_h7_sensors.mag_ok == 1u);
  CHECK(nearf(g_h7_sensors.acc_norm_g, 1.0f, 0.01f));
  CHECK(g_h7_sensors.tilt_valid == 1u);
  CHECK(nearf(g_h7_sensors.mag_cal_norm_uT, 42.43f, 0.2f));
  CHECK(g_h7_sensors.mag_valid == 1u);
  CHECK(g_h7_sensors.sanity_flags == 0u);
  CHECK(g_h7_sensors.alarm_flags == 0u);

  /* Formattazione CSV per log su USART3 VCP */
  {
    char csv[128];
    int n = Robokit_SensorsTest_FormatCsv(2000u, csv, sizeof(csv));
    CHECK(n > 0);
    CHECK(strcmp(csv, "S,2000,0,0,1000,0,0,0,-603,-207,780\r\n") == 0);
    CHECK(Robokit_SensorsTest_FormatCsv(2000u, NULL, sizeof(csv)) == 0);
  }

  /* Rotazione +90 dps per 1 secondo (10 passi da 100 ms) -> yaw_int_deg ~ +90 */
  fake.gyro_mdps.z = 90000;
  for (t = 2100u; t <= 3000u; t += 100u)
  {
    Robokit_SensorsTest_Step(t);
  }
  CHECK(nearf(g_h7_sensors.yaw_int_deg, 90.0f, 0.2f));
  CHECK(nearf(g_h7_sensors.gyro_peak_dps, 90.0f, 0.2f));
  CHECK((g_h7_sensors.sanity_flags & H7_SNSR_FLAG_GYRO_HIGH) != 0u);

  /* Anomalie norma accelerometro e magnetometro disturbato (magnete vicino) */
  fake.gyro_mdps.z = 0;
  fake.acc_mg.z = 200;     /* 0.2 g -> fuori [0.92, 1.12] */
  fake.mag_mgauss.x = 5000; fake.mag_mgauss.y = 0; fake.mag_mgauss.z = 0; /* 500 uT -> disturbato */
  Robokit_SensorsTest_Step(3100u);
  CHECK(g_h7_sensors.tilt_valid == 0u);
  CHECK(g_h7_sensors.mag_valid == 0u);
  CHECK((g_h7_sensors.sanity_flags & H7_SNSR_FLAG_ACC_NORM_OUT) != 0u);
  CHECK((g_h7_sensors.sanity_flags & H7_SNSR_FLAG_MAG_NORM_OUT) != 0u);
  CHECK((g_h7_sensors.alarm_flags & H7_SNSR_ALARM_MAG_DISTURBED) != 0u);

  /* Guasto lettura magnetometro e giroscopio: errori contati, yaw non salta sul gap */
  fake.acc_mg.z = 1000;
  fake.mag_fail = 1u;
  fake.gyro_fail = 1u;
  float yaw_before = g_h7_sensors.yaw_int_deg;
  Robokit_SensorsTest_Step(3200u);
  CHECK(g_h7_sensors.mag_err == 1u);
  CHECK(g_h7_sensors.gyro_err == 1u);
  CHECK((g_h7_sensors.sanity_flags & H7_SNSR_FLAG_MAG_ERR) != 0u);
  CHECK((g_h7_sensors.sanity_flags & H7_SNSR_FLAG_IMU_ERR) != 0u);
  fake.gyro_fail = 0u;
  fake.mag_fail = 0u;
  fake.gyro_mdps.z = 90000;
  fake.mag_mgauss.x = -603; fake.mag_mgauss.y = -207; fake.mag_mgauss.z = 780;
  Robokit_SensorsTest_Step(3300u); /* primo campione dopo gap: riarma timestamp, non integra */
  CHECK(nearf(g_h7_sensors.yaw_int_deg, yaw_before, 0.01f));

  /* 11. Comando cmd_reinit + calibrazione automatica bias gyro + deadband */
  g_h7_sensors.cmd_reinit = 1u;
  Robokit_SensorsTest_Step(3400u);
  CHECK(g_h7_sensors.cmd_reinit == 0u);
  CHECK(g_h7_sensors.init_done == 1u);
  CHECK(g_h7_sensors.step_count == 0u);
  CHECK(g_h7_sensors.gyro_bias_ready == 0u);

  fake.acc_mg.x = 0; fake.acc_mg.y = 0; fake.acc_mg.z = 1000;
  fake.gyro_mdps.x = -740; fake.gyro_mdps.y = 70; fake.gyro_mdps.z = 800; /* bias +0.8 dps su Z */
  for (uint32_t k = 0u; k < H7_GYRO_BIAS_SAMPLES; k++)
  {
    Robokit_SensorsTest_Step(4000u + (k * 20u));
  }
  CHECK(g_h7_sensors.gyro_bias_ready == 1u);
  CHECK(nearf(g_h7_sensors.gyro_bias_dps.x, -0.74f, 0.02f));
  CHECK(nearf(g_h7_sensors.gyro_bias_dps.z,  0.80f, 0.02f));

  /* Reset stats mantiene il bias; rumore residuo +0.5 dps < deadband 1.2 dps -> yaw resta fermo */
  g_h7_sensors.cmd_reset_stats = 1u;
  fake.gyro_mdps.z = 1300; /* 1.3 - 0.8 = 0.5 dps < 1.2 dps deadband */
  for (uint32_t k = 0u; k < 20u; k++)
  {
    Robokit_SensorsTest_Step(6000u + (k * 20u));
  }
  CHECK(g_h7_sensors.gyro_bias_ready == 1u);
  CHECK(nearf(g_h7_sensors.yaw_int_deg, 0.0f, 1e-4f));

  /* 12. Debounce + isteresi tilt warning (30 deg -> ON, 22 deg -> resta ON, 18 deg -> OFF) */
  fake.gyro_mdps.x = -740; fake.gyro_mdps.y = 70; fake.gyro_mdps.z = 800;
  fake.acc_mg.x = 500; fake.acc_mg.y = 0; fake.acc_mg.z = 866; /* pitch ~ -30 deg */
  for (uint32_t k = 0u; k < H7_SNSR_DEBOUNCE_WARN_STEPS; k++)
  {
    Robokit_SensorsTest_Step(7000u + (k * 20u));
  }
  CHECK((g_h7_sensors.alarm_flags & H7_SNSR_ALARM_TILT_WARN) != 0u);
  CHECK((g_h7_sensors.alarm_flags & H7_SNSR_ALARM_TILT_STOP) == 0u);

  fake.acc_mg.x = 375; fake.acc_mg.y = 0; fake.acc_mg.z = 927; /* pitch ~ -22 deg: isteresi mantiene ON */
  Robokit_SensorsTest_Step(7300u);
  CHECK((g_h7_sensors.alarm_flags & H7_SNSR_ALARM_TILT_WARN) != 0u);

  fake.acc_mg.x = 309; fake.acc_mg.y = 0; fake.acc_mg.z = 951; /* pitch ~ -18 deg < 20 deg: rientra OFF */
  Robokit_SensorsTest_Step(7320u);
  CHECK((g_h7_sensors.alarm_flags & H7_SNSR_ALARM_TILT_WARN) == 0u);

  /* 13. Debounce tilt STOP (45 deg per 13 campioni) e gyro overspeed (250 dps per 10 campioni) */
  fake.acc_mg.x = 707; fake.acc_mg.y = 0; fake.acc_mg.z = 707; /* pitch ~ -45 deg */
  fake.gyro_mdps.z = 250800; /* 250 dps dopo sottrazione bias 0.8 dps */
  for (uint32_t k = 0u; k < H7_SNSR_DEBOUNCE_STOP_STEPS; k++)
  {
    Robokit_SensorsTest_Step(8000u + (k * 20u));
  }
  CHECK((g_h7_sensors.alarm_flags & H7_SNSR_ALARM_TILT_STOP) != 0u);
  CHECK((g_h7_sensors.alarm_flags & H7_SNSR_ALARM_GYRO_OVERSPEED) != 0u);

  if (fails != 0)
  {
    printf("%d controlli falliti\n", fails);
    return 1;
  }
  printf("test_h7_sensors ok\n");
  return 0;
}
