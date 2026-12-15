/**
 * @file    usart.h (finto, solo per i test sul PC)
 * @brief   Il minimo della HAL UART che serve a sabertooth.c: i byte mandati
 *          finiscono in un buffer da leggere nei test, il tempo è finto.
 */
#ifndef USART_H
#define USART_H

#include <stdint.h>

typedef enum { HAL_OK = 0, HAL_ERROR = 1 } HAL_StatusTypeDef;
typedef struct { int ready; } UART_HandleTypeDef;

extern UART_HandleTypeDef hlpuart1;

HAL_StatusTypeDef HAL_UART_Transmit(UART_HandleTypeDef *h, const uint8_t *data,
                                    uint16_t len, uint32_t timeout);
uint32_t HAL_GetTick(void);
void HAL_Delay(uint32_t ms);

#endif /* USART_H */
