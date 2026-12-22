/**
  * @file  bsp_rs485.h
  * @brief RS485 半双工硬件封装（USART3 + PA15 自动切向，事件透传给上层组件）
  */

#ifndef BSP_RS485_H
#define BSP_RS485_H

#ifdef __cplusplus
extern "C" {
#endif /* __cplusplus */

#include "bsp_uart.h"

bool Bsp_RS485_Init(uint16_t rx_buf_size, BspUartEventCb_t event_cb);
bool Bsp_RS485_IsTxReady(void);
bool Bsp_RS485_Send(const uint8_t *data, uint16_t len);

#ifdef __cplusplus
}
#endif /* __cplusplus */

#endif /* BSP_RS485_H */
