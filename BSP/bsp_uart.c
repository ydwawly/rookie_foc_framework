/**
  * @file  bsp_uart.c
  * @brief 多实例事件驱动串口实现（静态缓冲池 + HAL ReceiveToIdle DMA/IT）
  */

/* Includes */
#include "bsp_uart.h"
#include "usart.h"
#include <string.h>

/* 私有宏与类型 */
#define BSP_UART_MEM_POOL_SIZE 1024U /*!< 全串口接收静态总内存池大小 (字节) */
#define BSP_UART_TX_TIMEOUT_MS 100U /*!< 阻塞发送超时上限 (ms) */

struct BspUart_s
{
    bool in_use; /*!< 实例已注册标志 */
    UART_HandleTypeDef *huart; /*!< 绑定的 HAL 串口句柄 */
    BspUartEventCb_t event_cb; /*!< 统一事件回调 */
    BspUartRxMode_t rx_mode; /*!< 接收模式 */
    uint16_t recv_buff_size; /*!< 底层接收缓冲区长度 (字节) */
    uint8_t *recv_buff; /*!< DMA/IT 硬件接收缓冲区 */
    uint8_t *process_buff; /*!< CIRCULAR 模式拼合连续切片的中间缓冲 */
    uint16_t last_dma_pos; /*!< CIRCULAR 模式上次已处理的 DMA 写偏移 */
};

/* 私有变量 */
static BspUart_t uart_pool[BSP_UART_MAX_CNT]; /*!< 静态串口实例表 */
static uint8_t uart_mem_pool[BSP_UART_MEM_POOL_SIZE] __attribute__((aligned(4))); /*!< 静态缓冲内存池 */
static uint32_t uart_mem_used = 0U; /*!< 静态内存池已分配字节数 */

/* 私有函数声明 */
static uint8_t *UART_StaticAlloc(uint32_t size);
static UART_HandleTypeDef *UART_IdToHandle(BspUartId_t id);
static BspUart_t *UART_FindByHandle(const UART_HandleTypeDef *huart);
static void UART_ClearErrors(UART_HandleTypeDef *huart);
static void UART_CircularRxHandler(BspUart_t *inst, uint16_t dma_pos);

/* 对外函数 */

/**
  * @brief  注册串口实例、分配静态接收缓冲并启动接收服务
  * @param  cfg 串口初始化配置指针
  * @retval 成功返回实例指针；参数非法、重复注册、DMA 模式不匹配或池空间不足返回 NULL
  */
BspUart_t *Bsp_Uart_Register(const BspUartConfig_t *cfg)
{
    if (cfg == NULL || cfg->id >= BSP_UART_MAX_CNT ||
        cfg->recv_buff_size == 0U || cfg->recv_buff_size > BSP_UART_RXBUFF_LIMIT)
    {
        return NULL;
    }

    BspUart_t *inst = &uart_pool[cfg->id];

    if (inst->in_use)
    {
        return NULL;
    }

    UART_HandleTypeDef *huart = UART_IdToHandle(cfg->id);

    if (huart == NULL)
    {
        return NULL;
    }

    /* CIRCULAR 模式要求底层 RX DMA 必须为循环模式 */
    if (cfg->rx_mode == BSP_UART_RX_CIRCULAR)
    {
        if (huart->hdmarx == NULL || huart->hdmarx->Init.Mode != DMA_CIRCULAR)
        {
            return NULL;
        }
    }

    /* 从静态内存池切分接收缓冲（CIRCULAR 额外分配连续拼合缓冲） */
    uint8_t *rx_buf = UART_StaticAlloc(cfg->recv_buff_size);

    if (rx_buf == NULL)
    {
        return NULL;
    }

    uint8_t *proc_buf = NULL;

    if (cfg->rx_mode == BSP_UART_RX_CIRCULAR)
    {
        proc_buf = UART_StaticAlloc(cfg->recv_buff_size);
        if (proc_buf == NULL)
        {
            return NULL;
        }
    }

    memset(inst, 0, sizeof(*inst));
    inst->huart = huart;
    inst->event_cb = cfg->event_callback;
    inst->rx_mode = cfg->rx_mode;
    inst->recv_buff_size = cfg->recv_buff_size;
    inst->recv_buff = rx_buf;
    inst->process_buff = proc_buf;
    memset(inst->recv_buff, 0, inst->recv_buff_size);

    inst->in_use = true;
    Bsp_Uart_ServiceInit(inst);
    return inst;
}

/**
  * @brief 启动或重启串口 ReceiveToIdle 接收服务（有 DMA 走 DMA，无 DMA 走 IT）
  * @param inst 串口实例指针
  */
void Bsp_Uart_ServiceInit(BspUart_t *inst)
{
    if (inst == NULL || !inst->in_use || inst->huart == NULL)
    {
        return;
    }

    UART_HandleTypeDef *huart = inst->huart;

    UART_ClearErrors(huart);

    if (huart->hdmarx != NULL)
    {
        if (inst->rx_mode == BSP_UART_RX_CIRCULAR)
        {
            inst->last_dma_pos = 0U;
            (void)HAL_UARTEx_ReceiveToIdle_DMA(huart, inst->recv_buff, inst->recv_buff_size);
        }
        else
        {
            if (HAL_UARTEx_ReceiveToIdle_DMA(huart, inst->recv_buff, inst->recv_buff_size) == HAL_OK)
            {
                /* NORMAL 模式屏蔽半满中断，仅在 IDLE 或满缓冲时交付整帧 */
                __HAL_DMA_DISABLE_IT(huart->hdmarx, DMA_IT_HT);
            }
        }
    }
    else
    {
        (void)HAL_UARTEx_ReceiveToIdle_IT(huart, inst->recv_buff, inst->recv_buff_size);
    }
}

/**
  * @brief  发送数据到指定串口
  * @param  inst 串口实例指针
  * @param  send_buf 待发送数据指针（IT/DMA 模式下须在发送完成前保持有效）
  * @param  send_size 待发送字节数
  * @param  mode 发送传输模式（阻塞 / 中断 / DMA）
  * @retval true 发送启动或完成成功；false 参数无效、发送忙或缺少 TX DMA
  */
bool Bsp_Uart_Send(BspUart_t *inst, const uint8_t *send_buf, uint16_t send_size, BspUartTxMode_t mode)
{
    if (inst == NULL || !inst->in_use || send_buf == NULL || send_size == 0U)
    {
        return false;
    }

    switch (mode)
    {
        case BSP_UART_TX_BLOCKING:
            return (HAL_UART_Transmit(inst->huart, (uint8_t *)send_buf,
                                      send_size, BSP_UART_TX_TIMEOUT_MS) == HAL_OK);

        case BSP_UART_TX_IT:
            return (HAL_UART_Transmit_IT(inst->huart, (uint8_t *)send_buf, send_size) == HAL_OK);

        case BSP_UART_TX_DMA:
            if (inst->huart->hdmatx == NULL)
            {
                return false;
            }
            return (HAL_UART_Transmit_DMA(inst->huart, (uint8_t *)send_buf, send_size) == HAL_OK);

        default:
            return false;
    }
}

/**
  * @brief  查询串口发送链路是否空闲
  * @param  inst 串口实例指针
  * @retval true 发送链路空闲可发；false 发送忙或实例无效
  */
bool Bsp_Uart_IsTxReady(const BspUart_t *inst)
{
    if (inst == NULL || !inst->in_use || inst->huart == NULL)
    {
        return false;
    }

    HAL_UART_StateTypeDef state = inst->huart->gState;

    return (state == HAL_UART_STATE_READY || state == HAL_UART_STATE_BUSY_RX);
}

/* HAL 中断回调 */

/**
  * @brief HAL 串口接收事件回调（统一处理 IDLE / HT / TC）
  * @param huart 触发事件的 HAL 串口句柄
  * @param size NORMAL 模式为本帧字节数；CIRCULAR 模式为当前 DMA 写入偏移
  */
void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t size)
{
    BspUart_t *inst = UART_FindByHandle(huart);

    if (inst == NULL)
    {
        return;
    }

    if (inst->rx_mode == BSP_UART_RX_CIRCULAR)
    {
        UART_CircularRxHandler(inst, size);
    }
    else
    {
        if (size > 0U && inst->event_cb != NULL)
        {
            inst->event_cb(inst, BSP_UART_EVENT_RX_CPLT, inst->recv_buff, size);
        }

        Bsp_Uart_ServiceInit(inst);
    }
}

/**
  * @brief HAL 串口发送彻底完成回调（TC 停止位发出后触发）
  * @param huart 触发事件的 HAL 串口句柄
  */
void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart)
{
    BspUart_t *inst = UART_FindByHandle(huart);

    if (inst != NULL && inst->event_cb != NULL)
    {
        inst->event_cb(inst, BSP_UART_EVENT_TX_CPLT, NULL, 0U);
    }
}

/**
  * @brief HAL 串口硬件错误回调：上报错误事件并中止重启接收
  * @param huart 触发错误的 HAL 串口句柄
  */
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    BspUart_t *inst = UART_FindByHandle(huart);

    if (inst == NULL)
    {
        return;
    }

    if (inst->event_cb != NULL)
    {
        inst->event_cb(inst, BSP_UART_EVENT_ERROR, NULL, 0U);
    }

    HAL_UART_AbortReceive(huart);
    Bsp_Uart_ServiceInit(inst);
}

/* 私有函数实现 */

/* 启动期 4 字节对齐静态线性切分，零堆碎片 */
static uint8_t *UART_StaticAlloc(uint32_t size)
{
    uint32_t aligned = (size + 3U) & ~3U;

    if ((uart_mem_used + aligned) > BSP_UART_MEM_POOL_SIZE)
    {
        return NULL;
    }

    uint8_t *ptr = &uart_mem_pool[uart_mem_used];

    uart_mem_used += aligned;
    return ptr;
}

/* 将板级串口枚举映射至 HAL 句柄 */
static UART_HandleTypeDef *UART_IdToHandle(BspUartId_t id)
{
    switch (id)
    {
        case BSP_UART_1:
            return &huart1;

        case BSP_UART_2:
            return &huart2;

        case BSP_UART_3:
            return &huart3;

        default:
            return NULL;
    }
}

/* 根据 HAL 串口句柄反查已注册实例 */
static BspUart_t *UART_FindByHandle(const UART_HandleTypeDef *huart)
{
    for (uint32_t i = 0U; i < BSP_UART_MAX_CNT; ++i)
    {
        if (uart_pool[i].in_use && uart_pool[i].huart == huart)
        {
            return &uart_pool[i];
        }
    }

    return NULL;
}

/* 清除 ORE/NE/FE/PE 标志并冲刷 RDR，防止重启接收后首帧乱码 */
static void UART_ClearErrors(UART_HandleTypeDef *huart)
{
    __HAL_UART_CLEAR_FLAG(huart, UART_CLEAR_OREF | UART_CLEAR_NEF |
                          UART_CLEAR_FEF | UART_CLEAR_PEF);
    volatile uint32_t dummy = huart->Instance->RDR;
    (void)dummy;
}

/* CIRCULAR 模式位置差分：提取增量字节并拼合为连续切片交付给回调 */
static void UART_CircularRxHandler(BspUart_t *inst, uint16_t dma_pos)
{
    if (dma_pos >= inst->recv_buff_size)
    {
        dma_pos = 0U;
    }

    if (dma_pos == inst->last_dma_pos)
    {
        return;
    }

    uint16_t copy_len = 0U;

    if (dma_pos > inst->last_dma_pos)
    {
        copy_len = (uint16_t)(dma_pos - inst->last_dma_pos);
        memcpy(inst->process_buff, &inst->recv_buff[inst->last_dma_pos], copy_len);
    }
    else
    {
        uint16_t tail_len = (uint16_t)(inst->recv_buff_size - inst->last_dma_pos);
        uint16_t head_len = dma_pos;

        copy_len = (uint16_t)(tail_len + head_len);
        memcpy(inst->process_buff, &inst->recv_buff[inst->last_dma_pos], tail_len);
        if (head_len > 0U)
        {
            memcpy(&inst->process_buff[tail_len], inst->recv_buff, head_len);
        }
    }

    inst->last_dma_pos = dma_pos;

    if (inst->event_cb != NULL)
    {
        inst->event_cb(inst, BSP_UART_EVENT_RX_CPLT, inst->process_buff, copy_len);
    }
}
