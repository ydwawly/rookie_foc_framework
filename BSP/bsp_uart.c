/**
  * @file bsp_uart.c
  * @brief 板载 USART1 非阻塞 DMA 发送极简封装
  * @note v1 教学样板仅使用 USART1 单向上传 VOFA+ 调试波形，外设与 TX DMA 通道已在 CubeMX usart.c 初始化；
  *       屏蔽 HAL 句柄细节，让上层 Modules/Vofa 不直接依赖 STM32 HAL 头文件。
  */

/* Includes */
#include "bsp_uart.h"
#include "usart.h"

/* 对外函数 */

/**
  * @brief 查询 USART1 发送通道是否空闲可提交下一帧
  * @retval true 上一帧 DMA 已彻底发完，可以安全改写发送缓存；false 发送进行中
  */
bool Bsp_Uart_IsTxReady(void)
{
    /* HAL 在 DMA 发送完成并经 TC 中断收尾后，才将 gState 切回 HAL_UART_STATE_READY */
    return huart1.gState == HAL_UART_STATE_READY;
}

/**
  * @brief 启动一次 USART1 非阻塞 DMA 帧发送
  * @param data 待发送缓存首地址（须为静态或全局内存，发送完成前严禁修改或释放）
  * @param size 帧长度 (字节)
  * @retval true HAL DMA 请求已受理；false 通道忙或硬件配置异常
  */
bool Bsp_Uart_SendDMA(const uint8_t *data, uint16_t size)
{
    return HAL_UART_Transmit_DMA(&huart1, data, size) == HAL_OK;
}
