/**
  ******************************************************************************
  * @file    identify_flux.h
  * @brief   永磁磁链自动辨识对外接口（双速差分法）。
  *          闭环旋转状态下测量两个转速点的稳态电压/电流，
  *          差分消去 Rs、Ld/Lq 与死区残余压降，解算永磁磁链 ψf：
  *           + 低速/高速两点固定机械行程采样（各 2 圈）
  *           + 零速外推死区残余压降补偿
  *           + 超速、电压饱和、超时保护，结束后恢复用户指令
  ******************************************************************************
  */

/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef ROOKIE_FOC_FRAMEWORK_IDENTIFY_FLUX_H
#define ROOKIE_FOC_FRAMEWORK_IDENTIFY_FLUX_H

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include "motor.h"
#include <stdbool.h>

/* Exported constants --------------------------------------------------------*/
/** @defgroup IDENTIFY_FLUX_Exported_Constants 辨识时序与阈值参数
  * @brief    20kHz 时钟：20 tick = 1ms
  * @{
  */
#define FLUX_SAMPLE_TRAVEL_RAD (2.0f * FOC_TWO_PI) /*!< 每档采样固定机械行程：2 个完整机械圈，保证角速度统计精度 */
#define FLUX_SETTLE_TICKS 8000U /*!< 稳速等待时长：400ms，等待转速与电流完全稳态 */
#define FLUX_RAMP_TIMEOUT 80000U /*!< 单段升/降速超时保护：4s */
#define FLUX_STOP_HOLD_TICKS 2000U /*!< 降速至 10rpm 以下后保持时长：100ms，平稳停机 */
/**
  * @}
  */

/* Exported types ------------------------------------------------------------*/
/**
  * @brief 单转速工作点的稳态平均数据
  * @note  存储一个转速点的全部采样均值，用于两点差分计算磁链
  */
typedef struct
{
    float ud_avg; /*!< d 轴平均电压 (V) */
    float uq_avg; /*!< q 轴平均电压 (V) */
    float id_avg; /*!< d 轴平均电流 (A) */
    float iq_avg; /*!< q 轴平均电流 (A) */
    float cd_avg; /*!< 实测相电流方向矢量在 d 轴的均值投影，用于相位校验 */
    float cq_avg; /*!< 实测相电流方向矢量在 q 轴的均值投影，用于相位校验 */
    float sample_sec; /*!< 采满 2 个机械圈的实际耗时 (s) */
    float we_avg; /*!< 平均电角速度 (rad/s) */
} FluxPoint_t;

/* Exported functions --------------------------------------------------------*/
/** @defgroup IDENTIFY_FLUX_Exported_Functions 磁链辨识对外接口
  * @brief    函数详细说明见 identify_flux.c 定义处
  * @{
  */
bool IdentifyFlux_Start(Motor_t *m);
void IdentifyFlux_Abort(Motor_t *m);
bool IdentifyFlux_PreTick(Motor_t *m);
void IdentifyFlux_PostTick(Motor_t *m, float sin_t, float cos_t);
void IdentifyFlux_Process(Motor_t *m);
CalibStatus_t IdentifyFlux_GetStatus(void);
float IdentifyFlux_GetResult(void);
/**
  * @}
  */

#ifdef __cplusplus
}
#endif

#endif /* ROOKIE_FOC_FRAMEWORK_IDENTIFY_FLUX_H */