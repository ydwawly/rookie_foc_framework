/**
  * @file bsp_uart.h
  * @brief USART1 DMA 发送接口
  */

#ifndef BSP_UART_H
#define BSP_UART_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdbool.h>
#include <stdint.h>

bool Bsp_Uart_IsTxReady(void);
bool Bsp_Uart_SendDMA(const uint8_t *data, uint16_t size);

#ifdef __cplusplus
}
#endif

#endif /* BSP_UART_H */
