/**
  * @file  bsp_rs485.c
  * @brief RS485 半双工驱动实现（SP3485EN：发送前拉高 PA15，TC/ERROR 自动切回接收）
  */

/* Includes */
#include "bsp_rs485.h"
#include "main.h"

/* 私有变量 */
static BspUart_t *rs485_uart = NULL; /*!< 绑定的底层 USART3 实例 */
static BspUartEventCb_t user_cb = NULL; /*!< 上层协议组件注册的事件回调 */
static volatile bool tx_busy = false; /*!< 半双工发送中标志（用于屏蔽发送期接收噪声） */

/* 私有函数声明 */
static inline void RS485_SetTxMode(void);
static inline void RS485_SetRxMode(void);
static void RS485_EventBridge(BspUart_t *inst, BspUartEvent_t event,
                              const uint8_t *data_ptr, uint16_t data_len);

/* 对外函数 */

/**
  * @brief  初始化 RS485 半双工收发器并注册 USART3 事件服务
  * @param  rx_buf_size 单帧接收缓冲区大小，范围 (0, BSP_UART_RXBUFF_LIMIT] (字节)
  * @param  event_cb 上层协议事件回调，可为 NULL
  * @retval true 初始化成功；false 串口注册失败
  */
bool Bsp_RS485_Init(uint16_t rx_buf_size, BspUartEventCb_t event_cb)
{
    if (rs485_uart != NULL)
    {
        return true;
    }

    RS485_SetRxMode();
    tx_busy = false;
    user_cb = event_cb;

    BspUartConfig_t cfg =
    {
        .id = BSP_UART_3,
        .event_callback = RS485_EventBridge,
        .rx_mode = BSP_UART_RX_NORMAL,
        .recv_buff_size = rx_buf_size
    };

    rs485_uart = Bsp_Uart_Register(&cfg);
    return (rs485_uart != NULL);
}

/**
  * @brief  查询 RS485 发送链路是否空闲
  * @retval true 空闲可发；false 未初始化或正在发送
  */
bool Bsp_RS485_IsTxReady(void)
{
    return (rs485_uart != NULL) && !tx_busy && Bsp_Uart_IsTxReady(rs485_uart);
}

/**
  * @brief  非阻塞发送 RS485 数据帧（末字节停止位发出后自动切回接收态）
  * @param  data 待发送数据指针（须在 TX_CPLT 回调前保持有效，勿传局部栈数组）
  * @param  len 待发送字节数
  * @retval true 已启动发送；false 参数无效、未初始化或发送忙
  */
bool Bsp_RS485_Send(const uint8_t *data, uint16_t len)
{
    if (data == NULL || len == 0U || !Bsp_RS485_IsTxReady())
    {
        return false;
    }

    tx_busy = true;
    RS485_SetTxMode();

    if (!Bsp_Uart_Send(rs485_uart, data, len, BSP_UART_TX_IT))
    {
        RS485_SetRxMode();
        tx_busy = false;
        return false;
    }

    return true;
}

/* 私有函数实现 */

/* 拉高 PA15 切入 SP3485EN 发送态 (DE=1, RE#=1) */
static inline void RS485_SetTxMode(void)
{
    RS485_EN_GPIO_Port->BSRR = RS485_EN_Pin;
}

/* 拉低 PA15 切入 SP3485EN 接收态 (DE=0, RE#=0) */
static inline void RS485_SetRxMode(void)
{
    RS485_EN_GPIO_Port->BRR = RS485_EN_Pin;
}

/* 桥接底层串口事件：先完成方向引脚切换，再透传给上层协议组件 */
static void RS485_EventBridge(BspUart_t *inst, BspUartEvent_t event,
                              const uint8_t *data_ptr, uint16_t data_len)
{
    if (event == BSP_UART_EVENT_TX_CPLT)
    {
        RS485_SetRxMode();
        tx_busy = false;
    }

    /* 发送期间忽略总线浮空噪声引发的误接收事件 */
    if (tx_busy && (event == BSP_UART_EVENT_RX_CPLT || event == BSP_UART_EVENT_ERROR))
    {
        return;
    }

    if (user_cb != NULL)
    {
        user_cb(inst, event, data_ptr, data_len);
    }
}
