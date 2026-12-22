/**
  * @file vofa.c
  */

#include "vofa.h"
#include "bsp_uart.h"
#include <string.h>

/* 私有宏与变量 */
#define VOFA_UART_ID BSP_UART_1 /*!< 绑定的板级串口（板载 CH340N 2 Mbps DMA） */
#define VOFA_TAIL_SIZE 4U /*!< JustFloat 帧尾长度 (字节) */
#define VOFA_TX_BUF_SIZE ((VOFA_MAX_CH * sizeof(float)) + VOFA_TAIL_SIZE) /*!< 发送缓冲大小 (字节) */

static const uint8_t vofa_tail[VOFA_TAIL_SIZE] = { 0x00U, 0x00U, 0x80U, 0x7FU };
static BspUart_t *vofa_uart = NULL; /*!< 已注册的串口实例 */
static uint8_t vofa_tx_buf[VOFA_TX_BUF_SIZE] __attribute__((aligned(4))); /*!< DMA 发送帧缓存 */

/* 对外函数 */

/**
  * @brief  初始化 VOFA+ 发送通道（注册 USART1 DMA）
  * @retval true 注册成功；false 串口已被占用或配置不匹配
  */
bool Mod_Vofa_Init(void)
{
    BspUartConfig_t cfg =
    {
        .id = VOFA_UART_ID,
        .event_callback = NULL,
        .rx_mode = BSP_UART_RX_CIRCULAR,
        .recv_buff_size = 16U
    };

    vofa_uart = Bsp_Uart_Register(&cfg);
    return (vofa_uart != NULL);
}

/**
  * @brief  按 JustFloat 协议发送一帧多通道浮点波形
  * @param  ch 浮点通道数组首地址
  * @param  count 通道数量，范围 [1, VOFA_MAX_CH]
  * @retval true 已提交 DMA 发送；false 未初始化、参数非法或上一帧尚未发完
  */
bool Mod_Vofa_Send(const float *ch, uint8_t count)
{
    if (vofa_uart == NULL || ch == NULL || count == 0U || count > VOFA_MAX_CH)
    {
        return false;
    }

    /* 上一帧 DMA 未发完时直接跳过，绝不阻塞且不踩坏发送缓冲 */
    if (!Bsp_Uart_IsTxReady(vofa_uart))
    {
        return false;
    }

    uint16_t data_bytes = (uint16_t)((uint16_t)count * (uint16_t)sizeof(float));

    memcpy(vofa_tx_buf, ch, data_bytes);
    memcpy(&vofa_tx_buf[data_bytes], vofa_tail, VOFA_TAIL_SIZE);

    return Bsp_Uart_Send(vofa_uart, vofa_tx_buf, (uint16_t)(data_bytes + VOFA_TAIL_SIZE), BSP_UART_TX_DMA);
}