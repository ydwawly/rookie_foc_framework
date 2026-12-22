/**
  * @file bsp_uart.c
  * @brief 板载 USART1 非阻塞 DMA 发送
  */

#include "bsp_uart.h"
#include "usart.h"

/**
  * @brief 查询 USART1 发送是否就绪
  * @retval true 可以提交下一帧
  */
bool Bsp_Uart_IsTxReady(void)
{
    return huart1.gState == HAL_UART_STATE_READY;
}

/**
  * @brief 提交 USART1 DMA 帧
  * @param data 缓冲区，发送完成前必须保持有效
  * @param size 帧长度 (字节)
  * @retval true DMA 已接收请求
  */
bool Bsp_Uart_SendDma(const uint8_t *data, uint16_t size)
{
    return HAL_UART_Transmit_DMA(&huart1, data, size) == HAL_OK;
}
