/**
  * @file  bsp_can.c
  * @brief Classic CAN 单实例驱动实现（FDCAN1，事件上抛至组件层）
  */

/* Includes */
#include "bsp_can.h"
#include "fdcan.h"
#include <string.h>

/* 私有宏定义 */
#define BSP_CAN_STD_ID_MASK 0x7FFU /*!< 11-bit 标准帧 ID 掩码 */
#define BSP_CAN_EXT_ID_MASK 0x1FFFFFFFU /*!< 29-bit 扩展帧 ID 掩码 */

/* 私有变量 */
static BspCanRxCb_t can_rx_cb = NULL; /*!< 上层组件注册的接收回调 */
static bool can_inited = false; /*!< FDCAN1 初始化完成标志 */
static volatile bool can_bus_off = false; /*!< 总线 Bus-Off 状态标志 */

/* 对外函数 */

/**
  * @brief  初始化 FDCAN1：默认接收全部 11-bit 标准帧进入 RX FIFO0 并启动控制器
  * @param  rx_cb 收到新帧时的中断回调，可为 NULL
  * @retval true 启动成功；false 过滤器或控制器启动失败
  */
bool Bsp_CAN_Init(BspCanRxCb_t rx_cb)
{
    can_rx_cb = rx_cb;
    can_bus_off = false;

    if (can_inited)
    {
        return true;
    }

    /* 默认掩码全 0：接收所有 11-bit 标准数据帧与标准远程帧进入 RX FIFO0 */
    FDCAN_FilterTypeDef filter =
    {
        .IdType = FDCAN_STANDARD_ID,
        .FilterIndex = 0U,
        .FilterType = FDCAN_FILTER_MASK,
        .FilterConfig = FDCAN_FILTER_TO_RXFIFO0,
        .FilterID1 = 0x000U,
        .FilterID2 = 0x000U
    };

    if (HAL_FDCAN_ConfigFilter(&hfdcan1, &filter) != HAL_OK)
    {
        return false;
    }

    if (HAL_FDCAN_ConfigGlobalFilter(&hfdcan1,FDCAN_REJECT,FDCAN_REJECT,
        FDCAN_FILTER_REMOTE,FDCAN_REJECT_REMOTE) != HAL_OK)
    {
        return false;
    }

    if (HAL_FDCAN_ActivateNotification(&hfdcan1,FDCAN_IT_RX_FIFO0_NEW_MESSAGE | FDCAN_IT_BUS_OFF,
                                       0U) != HAL_OK)
    {
        return false;
    }

    if (HAL_FDCAN_Start(&hfdcan1) != HAL_OK)
    {
        return false;
    }

    can_inited = true;
    return true;
}

/**
  * @brief  重新配置 11-bit 标准帧掩码过滤器（适用于 CANopen 按 Node-ID 硬过滤）
  * @param  filter_id 期望匹配的标准帧 ID (11-bit)
  * @param  filter_mask 掩码位（1 必须匹配，0 忽略；全 0 接收全部标准帧）
  * @retval true 配置并重启成功；false 未初始化或 HAL 操作失败
  */
bool Bsp_CAN_SetStdFilter(uint16_t filter_id, uint16_t filter_mask)
{
    if (!can_inited || HAL_FDCAN_Stop(&hfdcan1) != HAL_OK)
    {
        return false;
    }

    FDCAN_FilterTypeDef filter =
    {
        .IdType = FDCAN_STANDARD_ID,
        .FilterIndex = 0U,
        .FilterType = FDCAN_FILTER_MASK,
        .FilterConfig = FDCAN_FILTER_TO_RXFIFO0,
        .FilterID1 = (uint32_t)(filter_id & BSP_CAN_STD_ID_MASK),
        .FilterID2 = (uint32_t)(filter_mask & BSP_CAN_STD_ID_MASK)
    };

    return (HAL_FDCAN_ConfigFilter(&hfdcan1, &filter) == HAL_OK) && (HAL_FDCAN_Start(&hfdcan1) == HAL_OK);
}

/**
  * @brief  查询硬件发送 FIFO 是否空闲
  * @retval true 可发送新帧；false 未初始化、处于 Bus-Off 或 FIFO 已满
  */
bool Bsp_CAN_IsTxReady(void)
{
    if (!can_inited || can_bus_off)
    {
        return false;
    }

    return (HAL_FDCAN_GetTxFifoFreeLevel(&hfdcan1) > 0U);
}

/**
  * @brief  快捷发送 11-bit 标准数据帧
  * @param  std_id 11-bit 标准帧 ID
  * @param  data 负载数据指针（dlc 为 0 时可为 NULL）
  * @param  dlc 有效数据字节数 (0~8)
  * @retval true 成功压入发送 FIFO；false 参数非法、FIFO 满或处于 Bus-Off
  */
bool Bsp_CAN_Send(uint16_t std_id, const uint8_t *data, uint8_t dlc)
{
    if (dlc > BSP_CAN_MAX_DLC || (dlc > 0U && data == NULL))
    {
        return false;
    }

    BspCanFrame_t frame =
    {
        .id = std_id,
        .dlc = dlc,
        .is_ext = false,
        .is_rtr = false
    };

    if (dlc > 0U)
    {
        memcpy(frame.data, data, dlc);
    }

    return Bsp_CAN_SendFrame(&frame);
}

/**
  * @brief  发送完整 Classic CAN 报文（支持标准帧、扩展帧与远程请求帧 RTR）
  * @param  frame 报文结构体指针（硬件立即拷贝至报文 RAM，支持栈变量）
  * @retval true 成功压入发送 FIFO；false 参数非法、FIFO 满或处于 Bus-Off
  */
bool Bsp_CAN_SendFrame(const BspCanFrame_t *frame)
{
    if (frame == NULL || frame->dlc > BSP_CAN_MAX_DLC || !Bsp_CAN_IsTxReady())
    {
        return false;
    }

    /* 当前 STM32G4 HAL 中 DataLength 直接使用 0U..8U，无需左移 16 位 */
    FDCAN_TxHeaderTypeDef hdr =
    {
        .Identifier = frame->is_ext ? (frame->id & BSP_CAN_EXT_ID_MASK)
                                    : (frame->id & BSP_CAN_STD_ID_MASK),
        .IdType = frame->is_ext ? FDCAN_EXTENDED_ID : FDCAN_STANDARD_ID,
        .TxFrameType = frame->is_rtr ? FDCAN_REMOTE_FRAME : FDCAN_DATA_FRAME,
        .DataLength = (uint32_t)frame->dlc,
        .ErrorStateIndicator = FDCAN_ESI_ACTIVE,
        .BitRateSwitch = FDCAN_BRS_OFF,
        .FDFormat = FDCAN_CLASSIC_CAN,
        .TxEventFifoControl = FDCAN_NO_TX_EVENTS,
        .MessageMarker = 0U
    };

    return (HAL_FDCAN_AddMessageToTxFifoQ(&hfdcan1, &hdr, (uint8_t *)frame->data) == HAL_OK);
}

/**
  * @brief  查询 FDCAN1 是否处于 Bus-Off 状态
  * @retval true 处于 Bus-Off；false 正常
  */
bool Bsp_CAN_IsBusOff(void)
{
    return can_bus_off;
}

/**
  * @brief  执行 Bus-Off 脱离恢复（建议在主循环周期调用）
  * @retval true 正常或已重启恢复；false 未初始化或重启失败
  */
bool Bsp_CAN_RecoverBusOff(void)
{
    if (!can_inited)
    {
        return false;
    }

    if (!can_bus_off)
    {
        return true;
    }

    if (HAL_FDCAN_Stop(&hfdcan1) != HAL_OK)
    {
        return false;
    }

    can_bus_off = false;
    return (HAL_FDCAN_Start(&hfdcan1) == HAL_OK);
}

/* HAL 中断回调 */

/**
  * @brief HAL RX FIFO0 新报文回调：排空 FIFO0 并逐帧回调上层组件
  * @param hfdcan 触发事件的 HAL FDCAN 句柄
  * @param rx_fifo0_its FIFO0 中断标志位
  */
void HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef *hfdcan, uint32_t rx_fifo0_its)
{
    if (hfdcan->Instance != FDCAN1 || (rx_fifo0_its & FDCAN_IT_RX_FIFO0_NEW_MESSAGE) == 0U)
    {
        return;
    }

    while (HAL_FDCAN_GetRxFifoFillLevel(hfdcan, FDCAN_RX_FIFO0) > 0U)
    {
        FDCAN_RxHeaderTypeDef hdr;
        BspCanFrame_t frame;

        memset(&frame, 0, sizeof(frame));
        if (HAL_FDCAN_GetRxMessage(hfdcan, FDCAN_RX_FIFO0, &hdr, frame.data) != HAL_OK)
        {
            break;
        }

        frame.id = hdr.Identifier;
        frame.is_ext = (hdr.IdType == FDCAN_EXTENDED_ID);
        frame.is_rtr = (hdr.RxFrameType == FDCAN_REMOTE_FRAME);
        frame.dlc = (hdr.DataLength <= BSP_CAN_MAX_DLC) ? (uint8_t)hdr.DataLength : BSP_CAN_MAX_DLC;

        if (can_rx_cb != NULL)
        {
            can_rx_cb(&frame);
        }
    }
}

/**
  * @brief HAL 协议错误状态回调：监测并锁存 Bus-Off 状态
  * @param hfdcan 触发事件的 HAL FDCAN 句柄
  * @param error_status_its 错误状态中断标志位
  */
void HAL_FDCAN_ErrorStatusCallback(FDCAN_HandleTypeDef *hfdcan, uint32_t error_status_its)
{
    if (hfdcan->Instance != FDCAN1 || (error_status_its & FDCAN_IT_BUS_OFF) == 0U)
    {
        return;
    }

    FDCAN_ProtocolStatusTypeDef psr;

    if (HAL_FDCAN_GetProtocolStatus(hfdcan, &psr) == HAL_OK)
    {
        can_bus_off = (psr.BusOff != 0U);
    }
}
