/**
 * @file    lsm6dsv16bx.h (stub, solo per i test sul PC)
 * @brief   Tipi, costanti e prototipi minimi del driver LSM6DSV16BX usati da
 *          robokit_imu.c, robokit_accel.c e robokit_gyro.c.
 */
#ifndef LSM6DSV16BX_H
#define LSM6DSV16BX_H

#include <stdint.h>

#define LSM6DSV16BX_OK              0
#define LSM6DSV16BX_ERROR          -1

#define LSM6DSV16BX_I2C_BUS         0U
#define LSM6DSV16BX_I2C_ADD_L       0xD5U
#define LSM6DSV16BX_I2C_ADD_H       0xD7U
#define LSM6DSV16BX_ID              0x71U
#define LSM6DSV16BX_MAIN_MEM_BANK   0U

typedef int32_t (*LSM6DSV16BX_Init_Func)(void);
typedef int32_t (*LSM6DSV16BX_DeInit_Func)(void);
typedef int32_t (*LSM6DSV16BX_GetTick_Func)(void);
typedef void    (*LSM6DSV16BX_Delay_Func)(uint32_t);
typedef int32_t (*LSM6DSV16BX_WriteReg_Func)(uint16_t, uint16_t, uint8_t *, uint16_t);
typedef int32_t (*LSM6DSV16BX_ReadReg_Func)(uint16_t, uint16_t, uint8_t *, uint16_t);

typedef struct
{
  LSM6DSV16BX_Init_Func      Init;
  LSM6DSV16BX_DeInit_Func    DeInit;
  uint32_t                   BusType;
  uint8_t                    Address;
  LSM6DSV16BX_WriteReg_Func  WriteReg;
  LSM6DSV16BX_ReadReg_Func   ReadReg;
  LSM6DSV16BX_GetTick_Func   GetTick;
  LSM6DSV16BX_Delay_Func     Delay;
} LSM6DSV16BX_IO_t;

typedef struct
{
  LSM6DSV16BX_IO_t IO;
  uint8_t          is_initialized;
  uint8_t          acc_is_enabled;
  uint8_t          gyro_is_enabled;
} LSM6DSV16BX_Object_t;

typedef struct
{
  int32_t x;
  int32_t y;
  int32_t z;
} LSM6DSV16BX_Axes_t;

typedef struct
{
  int16_t x;
  int16_t y;
  int16_t z;
} LSM6DSV16BX_AxesRaw_t;

int32_t LSM6DSV16BX_RegisterBusIO(LSM6DSV16BX_Object_t *pObj, LSM6DSV16BX_IO_t *pIO);
int32_t LSM6DSV16BX_Set_Mem_Bank(LSM6DSV16BX_Object_t *pObj, uint8_t Val);
int32_t LSM6DSV16BX_ReadID(LSM6DSV16BX_Object_t *pObj, uint8_t *Id);
int32_t LSM6DSV16BX_Init(LSM6DSV16BX_Object_t *pObj);

int32_t LSM6DSV16BX_ACC_Enable(LSM6DSV16BX_Object_t *pObj);
int32_t LSM6DSV16BX_ACC_Disable(LSM6DSV16BX_Object_t *pObj);
int32_t LSM6DSV16BX_ACC_SetOutputDataRate(LSM6DSV16BX_Object_t *pObj, float Odr);
int32_t LSM6DSV16BX_ACC_SetFullScale(LSM6DSV16BX_Object_t *pObj, int32_t FullScale);
int32_t LSM6DSV16BX_ACC_Get_DRDY_Status(LSM6DSV16BX_Object_t *pObj, uint8_t *Status);
int32_t LSM6DSV16BX_ACC_GetAxes(LSM6DSV16BX_Object_t *pObj, LSM6DSV16BX_Axes_t *Acceleration);
int32_t LSM6DSV16BX_ACC_GetAxesRaw(LSM6DSV16BX_Object_t *pObj, LSM6DSV16BX_AxesRaw_t *Value);

int32_t LSM6DSV16BX_GYRO_Enable(LSM6DSV16BX_Object_t *pObj);
int32_t LSM6DSV16BX_GYRO_Disable(LSM6DSV16BX_Object_t *pObj);
int32_t LSM6DSV16BX_GYRO_SetOutputDataRate(LSM6DSV16BX_Object_t *pObj, float Odr);
int32_t LSM6DSV16BX_GYRO_SetFullScale(LSM6DSV16BX_Object_t *pObj, int32_t FullScale);
int32_t LSM6DSV16BX_GYRO_Get_DRDY_Status(LSM6DSV16BX_Object_t *pObj, uint8_t *Status);
int32_t LSM6DSV16BX_GYRO_GetAxes(LSM6DSV16BX_Object_t *pObj, LSM6DSV16BX_Axes_t *AngularRate);
int32_t LSM6DSV16BX_GYRO_GetAxesRaw(LSM6DSV16BX_Object_t *pObj, LSM6DSV16BX_AxesRaw_t *Value);

#endif /* LSM6DSV16BX_H */
