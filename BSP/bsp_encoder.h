//
// Created by Administrator on 2026/11/28.
//

#ifndef ROOKIE_FOC_FRAMEWORK_BSP_ENCODER_H
#define ROOKIE_FOC_FRAMEWORK_BSP_ENCODER_H

#define ENCODER_RAD_PER_LSB  (6.28318530718f / 65536.0f)

#include <stdbool.h>
#include <stdint.h>

/** @brief 初始化片选引脚并清空采样状态。 */
void Bsp_Encoder_Init(void);
/**
 * @brief 非阻塞发起一次 16 位 SPI DMA 读角度请求。
 * @note  通常在 20kHz 电流环末尾调用，供下一周期使用；若上次未完成则直接跳过。
 */
void Bsp_Encoder_TriggerRead(void);
/** @brief 供 HAL_SPI_TxRxCpltCallback 调用：拉高片选并更新角度。 */
void Bsp_Encoder_OnDmaComplete(void);
/** @brief 供 HAL_SPI_ErrorCallback 调用：异常时释放片选。 */
void Bsp_Encoder_OnError(void);
/** @brief 获取最新 16 位原始角度码值 (0 ~ 65535)。 */
uint16_t Bsp_Encoder_GetRaw(void);
/** @brief 获取最新单圈机械角度，范围 [0, 2π) rad。 */
float Bsp_Encoder_GetAngleRad(void);
/** @brief 获取自上次成功收到新帧以来经过的毫秒数（供保护模块判失联）。 */
uint32_t Bsp_Encoder_GetAgeMs(void);


#endif //ROOKIE_FOC_FRAMEWORK_BSP_ENCODER_H