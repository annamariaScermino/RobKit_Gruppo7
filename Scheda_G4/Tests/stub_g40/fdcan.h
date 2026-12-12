/**
 * @file    fdcan.h (finto, solo per i test sul PC)
 * @brief   Il minimo della HAL FDCAN che serve a can_g40.c, con una coda
 *          di ricezione e una di invio finte da riempire e leggere nei test.
 */
#ifndef FDCAN_H
#define FDCAN_H

#include <stdint.h>

typedef enum { HAL_OK = 0, HAL_ERROR = 1 } HAL_StatusTypeDef;

#define FDCAN_STANDARD_ID          0x00000000u
#define FDCAN_EXTENDED_ID          0x40000000u
#define FDCAN_DATA_FRAME           0x00000000u
#define FDCAN_DLC_BYTES_8          0x00000008u
#define FDCAN_ESI_ACTIVE           0x00000000u
#define FDCAN_BRS_OFF              0x00000000u
#define FDCAN_CLASSIC_CAN          0x00000000u
#define FDCAN_NO_TX_EVENTS         0x00000000u
#define FDCAN_RX_FIFO0             0x00000040u
#define FDCAN_FILTER_DUAL          0x00000001u
#define FDCAN_FILTER_TO_RXFIFO0    0x00000001u
#define FDCAN_ACCEPT_IN_RX_FIFO0   0x00000000u
#define FDCAN_REJECT               0x00000002u
#define FDCAN_REJECT_REMOTE        0x00000001u

typedef struct { uint32_t StdFiltersNbr; } FDCAN_InitTypeDef;
typedef struct { FDCAN_InitTypeDef Init; } FDCAN_HandleTypeDef;

typedef struct
{
  uint32_t IdType, FilterIndex, FilterType, FilterConfig, FilterID1, FilterID2;
} FDCAN_FilterTypeDef;

typedef struct
{
  uint32_t Identifier, IdType, TxFrameType, DataLength, ErrorStateIndicator;
  uint32_t BitRateSwitch, FDFormat, TxEventFifoControl, MessageMarker;
} FDCAN_TxHeaderTypeDef;

typedef struct { uint32_t Identifier, IdType, DataLength; } FDCAN_RxHeaderTypeDef;
typedef struct { uint32_t TxErrorCnt, RxErrorCnt; } FDCAN_ErrorCountersTypeDef;
typedef struct { uint32_t BusOff; } FDCAN_ProtocolStatusTypeDef;

extern FDCAN_HandleTypeDef hfdcan2;

void     Error_Handler(void);
uint32_t HAL_GetTick(void);
HAL_StatusTypeDef HAL_FDCAN_ConfigFilter(FDCAN_HandleTypeDef *h, FDCAN_FilterTypeDef *f);
HAL_StatusTypeDef HAL_FDCAN_ConfigGlobalFilter(FDCAN_HandleTypeDef *h, uint32_t non_std,
                                               uint32_t non_ext, uint32_t rej_std, uint32_t rej_ext);
HAL_StatusTypeDef HAL_FDCAN_Start(FDCAN_HandleTypeDef *h);
HAL_StatusTypeDef HAL_FDCAN_Stop(FDCAN_HandleTypeDef *h);
uint32_t HAL_FDCAN_GetRxFifoFillLevel(FDCAN_HandleTypeDef *h, uint32_t fifo);
HAL_StatusTypeDef HAL_FDCAN_GetRxMessage(FDCAN_HandleTypeDef *h, uint32_t fifo,
                                         FDCAN_RxHeaderTypeDef *hdr, uint8_t *data);
uint32_t HAL_FDCAN_GetTxFifoFreeLevel(FDCAN_HandleTypeDef *h);
HAL_StatusTypeDef HAL_FDCAN_AddMessageToTxFifoQ(FDCAN_HandleTypeDef *h,
                                                const FDCAN_TxHeaderTypeDef *hdr, const uint8_t *data);
HAL_StatusTypeDef HAL_FDCAN_GetErrorCounters(FDCAN_HandleTypeDef *h, FDCAN_ErrorCountersTypeDef *ec);
HAL_StatusTypeDef HAL_FDCAN_GetProtocolStatus(FDCAN_HandleTypeDef *h, FDCAN_ProtocolStatusTypeDef *ps);

#endif /* FDCAN_H */
