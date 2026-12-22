/**
  * @file  bsp_can.h
  * @brief Classic CAN 单实例封装（FDCAN1，0~8 字节，支持标准/扩展/远程帧）
  * @note  1. 驱动不内置帧队列，收到帧后通过回调交付给上层协议组件自行缓冲或解析
  *        2. 波特率、帧格式与 NVIC 中断优先级统一在 CubeMX 中配置
  */

#ifndef BSP_CAN_H
#define BSP_CAN_H

#ifdef __cplusplus
extern "C" {
#endif /* __cplusplus */

#include <stdbool.h>
#include <stdint.h>

#define BSP_CAN_MAX_DLC 8U /*!< Classic CAN 单帧最大负载长度 (字节) */

typedef struct
{
    uint32_t id; /*!< 11-bit 标准 ID 或 29-bit 扩展 ID */
    uint8_t dlc; /*!< 有效数据长度 (0~8 字节) */
    bool is_ext; /*!< 帧格式：true 扩展帧，false 标准帧 */
    bool is_rtr; /*!< 帧类型：true 远程请求帧 (RTR)，false 数据帧 */
    uint8_t data[BSP_CAN_MAX_DLC]; /*!< 帧负载数据 */
} BspCanFrame_t;

/**
  * @brief CAN 接收帧回调类型（运行于中断上下文，必须短小非阻塞）
  * @param frame 接收到的报文帧指针
  */
typedef void (*BspCanRxCb_t)(const BspCanFrame_t *frame);

bool Bsp_CAN_Init(BspCanRxCb_t rx_cb);
bool Bsp_CAN_SetStdFilter(uint16_t filter_id, uint16_t filter_mask);
bool Bsp_CAN_IsTxReady(void);
bool Bsp_CAN_Send(uint16_t std_id, const uint8_t *data, uint8_t dlc);
bool Bsp_CAN_SendFrame(const BspCanFrame_t *frame);
bool Bsp_CAN_IsBusOff(void);
bool Bsp_CAN_RecoverBusOff(void);

#ifdef __cplusplus
}
#endif /* __cplusplus */

#endif /* BSP_CAN_H */
