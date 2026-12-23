/**
  * @file vofa.c
  * @brief VOFA+ JustFloat 浮点波形打包与 DMA 非阻塞发送实现
  */

#include "vofa.h"
#include "bsp_uart.h"
#include <string.h>

/* 私有宏与变量 */
#define VOFA_TAIL_SIZE 4U /*!< JustFloat 帧尾长度 (字节) */
#define VOFA_TX_BUF_SIZE ((VOFA_MAX_CH * sizeof(float)) + VOFA_TAIL_SIZE) /*!< 发送缓冲大小 (字节) */

static const uint8_t vofa_tail[VOFA_TAIL_SIZE] = { 0x00U, 0x00U, 0x80U, 0x7FU };
static uint8_t vofa_tx_buf[VOFA_TX_BUF_SIZE] __attribute__((aligned(4))); /*!< DMA 发送帧缓存 */

/* 对外函数 */

/**
  * @brief  按 JustFloat 协议发送一帧多通道浮点波形
  * @param  ch 浮点通道数组首地址
  * @param  count 通道数量，范围 [1, VOFA_MAX_CH]
  * @retval true 已提交 DMA 发送；false 参数非法或上一帧尚未发完
  */
bool Mod_Vofa_Send(const float *ch, uint8_t count)
{
    if (ch == NULL || count == 0U || count > VOFA_MAX_CH)
    {
        return false;
    }

    /* 上一帧 DMA 未发完时直接跳过，绝不阻塞且不踩坏发送缓冲 */
    if (!Bsp_Uart_IsTxReady())
    {
        return false;
    }

    uint16_t data_bytes = (uint16_t)((uint16_t)count * (uint16_t)sizeof(float));

    memcpy(vofa_tx_buf, ch, data_bytes);
    memcpy(&vofa_tx_buf[data_bytes], vofa_tail, VOFA_TAIL_SIZE);

    return Bsp_Uart_SendDMA(vofa_tx_buf, (uint16_t)(data_bytes + VOFA_TAIL_SIZE));
}