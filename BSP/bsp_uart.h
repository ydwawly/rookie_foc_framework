/**
  * @file  bsp_uart.h
  * @brief 多实例事件驱动串口抽象（支持 Normal/Circular DMA 与 IT ReceiveToIdle）
  * @note  1. 内部使用静态内存池，无动态内存分配，对外不暴露 HAL 句柄
  *        2. 驱动本身不内置环形队列，仅通过事件回调交付数据，缓冲策略由上层组件自定
  *        3. 启用 DMA 时，串口全局中断与 RX/TX DMA 中断的抢占优先级必须完全相同
  */

#ifndef BSP_UART_H
#define BSP_UART_H

#ifdef __cplusplus
extern "C" {
#endif /* __cplusplus */

#include <stdbool.h>
#include <stdint.h>

#define BSP_UART_RXBUFF_LIMIT 512U /*!< 单个串口接收缓冲区容量上限 (字节) */

typedef enum
{
    BSP_UART_1 = 0U, /*!< USART1：板载 CH340N USB 串口 (2 Mbps, DMA TX/RX) */
    BSP_UART_2, /*!< USART2：扩展串口 PB3/PB4 (115200, IT) */
    BSP_UART_3, /*!< USART3：RS485 串口 PC10/PC11 (115200, IT) */
    BSP_UART_MAX_CNT /*!< 支持的最大物理串口数量 */
} BspUartId_t;

typedef enum
{
    BSP_UART_RX_NORMAL = 0U, /*!< 普通 IDLE 帧接收模式（DMA Normal 或 IT） */
    BSP_UART_RX_CIRCULAR = 1U /*!< 循环 DMA 接收模式（HT/TC/IDLE 位置差分） */
} BspUartRxMode_t;

typedef enum
{
    BSP_UART_TX_BLOCKING = 0U, /*!< 阻塞轮询发送 */
    BSP_UART_TX_IT = 1U, /*!< 中断非阻塞发送 */
    BSP_UART_TX_DMA = 2U /*!< DMA 非阻塞发送 */
} BspUartTxMode_t;

typedef enum
{
    BSP_UART_EVENT_RX_CPLT = 0U, /*!< 接收完成或 IDLE 截断（data_ptr 与 data_len 有效） */
    BSP_UART_EVENT_TX_CPLT, /*!< 发送彻底完成（TC 停止位发出，data_ptr=NULL, data_len=0） */
    BSP_UART_EVENT_ERROR /*!< 硬件传输出错并触发接收重启（ORE/FE/NE/PE） */
} BspUartEvent_t;

typedef struct BspUart_s BspUart_t;

/**
  * @brief 串口统一事件回调类型（运行于中断上下文，必须短小非阻塞且勿修改 data_ptr）
  * @param inst 触发事件的串口实例指针
  * @param event 串口事件类型
  * @param data_ptr 接收数据切片指针（仅 RX_CPLT 有效）
  * @param data_len 接收数据长度（仅 RX_CPLT 有效）
  */
typedef void (*BspUartEventCb_t)(BspUart_t *inst, BspUartEvent_t event,
                                 const uint8_t *data_ptr, uint16_t data_len);

typedef struct
{
    BspUartId_t id; /*!< 物理串口编号 */
    BspUartEventCb_t event_callback; /*!< 统一事件回调，不需要时可置 NULL */
    BspUartRxMode_t rx_mode; /*!< 接收模式（NORMAL / CIRCULAR） */
    uint16_t recv_buff_size; /*!< 接收缓冲区大小，范围 (0, BSP_UART_RXBUFF_LIMIT] (字节) */
} BspUartConfig_t;

BspUart_t *Bsp_Uart_Register(const BspUartConfig_t *cfg);
void Bsp_Uart_ServiceInit(BspUart_t *inst);
bool Bsp_Uart_Send(BspUart_t *inst, const uint8_t *send_buf, uint16_t send_size, BspUartTxMode_t mode);
bool Bsp_Uart_IsTxReady(const BspUart_t *inst);

#ifdef __cplusplus
}
#endif /* __cplusplus */

#endif /* BSP_UART_H */
