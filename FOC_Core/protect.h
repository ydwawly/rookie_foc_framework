/**
  ******************************************************************************
  * @file    protect.h
  * @brief   电机保护模块对外接口。
  *          仅保留物理级故障检测，按快慢两个节拍分层执行：
  *           + 20kHz 快环：三相瞬时过流，立即关断
  *           + 1kHz 慢环：母线过压/欠压（去抖）、编码器失联
  ******************************************************************************
  */

/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef ROOKIE_FOC_FRAMEWORK_PROTECT_H
#define ROOKIE_FOC_FRAMEWORK_PROTECT_H

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include <stdbool.h>
#include <stdint.h>

/* Exported constants --------------------------------------------------------*/
#define VBUS_DEBOUNCE_MS 3U /*!< 母线电压异常去抖时间：连续 3ms 超限才触发，防瞬态毛刺误报 */

/* Exported types ------------------------------------------------------------*/
/**
  * @brief 物理级故障标志（位掩码，可多个同时置位）
  */
typedef enum
{
    FAULT_NONE = 0U, /*!< 无故障 */
    FAULT_OVERCURRENT = (1U << 0), /*!< 相电流硬过流 (20kHz 立即关断) */
    FAULT_OVERVOLT = (1U << 1), /*!< 母线过压 (1kHz 去抖) */
    FAULT_UNDERVOLT = (1U << 2), /*!< 母线欠压 (1kHz 去抖) */
    FAULT_OVERTEMP = (1U << 3), /*!< 驱动/电机过温 (预留主循环) */
    FAULT_ENC_TIMEOUT = (1U << 4), /*!< 闭环运行期编码器失联 (1kHz) */
    FAULT_SENSORLESS_STALL = (1U << 5) /*!< 无感启动超时或闭环失步 (20kHz) */
} FaultFlags_t;

/* Exported functions --------------------------------------------------------*/
/* 前向声明，避免头文件循环依赖 */
struct Motor_s;

/** @defgroup PROTECT_Exported_Functions 保护模块对外接口
  * @brief    函数详细说明见 protect.c 定义处
  * @{
  */
bool Protect_CheckFast(struct Motor_s *m);
bool Protect_CheckSlow(struct Motor_s *m);
void Protect_Reset(void);
/**
  * @}
  */

#ifdef __cplusplus
}
#endif

#endif /* ROOKIE_FOC_FRAMEWORK_PROTECT_H */