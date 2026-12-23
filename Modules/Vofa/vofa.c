/**
  * @file vofa.c
  * @brief VOFA+ JustFloat 二进制浮点波形打包与 DMA 非阻塞发送实现
  * @note JustFloat 协议格式：[ch0..chN-1 小端 IEEE-754 float] + 4 字节固定帧尾 {0x00, 0x00, 0x80, 0x7F}（+Inf）；
  *       相比文本 printf，二进制打包无浮点格式化开销且带宽占用小，适合高频调试 FOC 电流/转速波形。
  */

/* Includes */
#include "vofa.h"
#include "bsp_uart.h"
#include <string.h>

/* 私有宏与变量 */
#define VOFA_TAIL_SIZE 4U /*!< JustFloat 协议固定帧尾长度 (字节) */
#define VOFA_TX_BUF_SIZE ((VOFA_MAX_CH * sizeof(float)) + VOFA_TAIL_SIZE) /*!< 单帧最大发送缓存长度 (字节) */

/* JustFloat 协议帧尾标识：小端字节序对应单精度正无穷 (+Inf)，供上位机自动同步帧边界 */
static const uint8_t vofa_tail[VOFA_TAIL_SIZE] = { 0x00U, 0x00U, 0x80U, 0x7FU };
/* 静态 4 字节对齐发送缓存：确保函数返回后 DMA 仍在后台读取期间内存持续有效且满足字对齐 */
static uint8_t vofa_tx_buf[VOFA_TX_BUF_SIZE] __attribute__((aligned(4)));

/* 对外函数 */

/**
  * @brief 按 JustFloat 协议打包并提交一帧多通道浮点波形的 DMA 发送
  * @param ch 浮点通道数组首地址
  * @param count 通道数量，合法范围 [1, VOFA_MAX_CH]
  * @retval true 已提交给 USART1 DMA 发送；false 参数非法或上一帧尚未发完（自动丢帧保实时）
  */
bool Mod_Vofa_Send(const float *ch, uint8_t count)
{
    /* 1. 入参合法性检查，防止空指针或越界写爆静态缓存 */
    if (ch == NULL || count == 0U || count > VOFA_MAX_CH)
    {
        return false;
    }

    /* 2. 串口 DMA 忙时直接放弃本帧：既不阻塞主循环，也避免覆盖正在被 DMA 搬运的 vofa_tx_buf */
    if (!Bsp_Uart_IsTxReady())
    {
        return false;
    }

    /* 3. 拼装 [浮点通道载荷 + 4 字节帧尾] 并触发非阻塞 DMA 发送 */
    uint16_t data_bytes = (uint16_t)((uint16_t)count * (uint16_t)sizeof(float));

    memcpy(vofa_tx_buf, ch, data_bytes);
    memcpy(&vofa_tx_buf[data_bytes], vofa_tail, VOFA_TAIL_SIZE);

    return Bsp_Uart_SendDMA(vofa_tx_buf, (uint16_t)(data_bytes + VOFA_TAIL_SIZE));
}
