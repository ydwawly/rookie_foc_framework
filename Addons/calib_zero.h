/**
  ******************************************************************************
  * @file    calib_zero.h
  * @brief   电角度零位校准模块对外接口。
  *          本模块通过「对齐 → 正扫 → 保持 → 反扫 → 保持」五阶段流程，
  *          标定编码器安装零位与方向，主要功能：
  *           + 0° 电角度软起对齐与双向匀速扫角
  *           + 编码器方向系数自动检测
  *           + 极对数估算与参数失配保护
  *           + 双向终点取中，消除齿槽滞环与摩擦偏差
  ******************************************************************************
  */

/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef ROOKIE_FOC_FRAMEWORK_CALIB_ZERO_H
#define ROOKIE_FOC_FRAMEWORK_CALIB_ZERO_H

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include "motor.h"
#include <stdbool.h>

/* Exported constants --------------------------------------------------------*/
/** @defgroup CALIB_ZERO_Exported_Constants 校准时序参数
  * @brief    以 20kHz 中断为节拍：20 tick = 1ms
  * @{
  */
#define CALIB_ALIGN_TICKS 10000U /*!< 0°电角度软起对齐时长：500ms，让转子平稳吸合到 d 轴 */
#define CALIB_SWEEP_TICKS 30000U /*!< 匀速扫角时长：1500ms，拖动转子旋转 1 个完整电周期(2π) */
#define CALIB_HOLD_TICKS 6000U /*!< 扫角终点静止等待时长：300ms，等待转子完全停稳 */
#define CALIB_SAMPLE_TICKS 2000U /*!< 稳态采样时长：100ms，多点平均计算零位，抑制采样噪声 */
/**
  * @}
  */

/* Exported functions --------------------------------------------------------*/
/** @defgroup CALIB_ZERO_Exported_Functions 零位校准对外接口
  * @brief    函数详细说明见 calib_zero.c 定义处
  * @{
  */
bool CalibZero_Start(Motor_t *m);
void CalibZero_Abort(Motor_t *m);
bool CalibZero_FastTick(Motor_t *m, float raw_angle, float *u_alpha, float *u_beta);
CalibStatus_t CalibZero_GetStatus(void);
float CalibZero_GetEstPolePairs(void);
/**
  * @}
  */

#ifdef __cplusplus
}
#endif

#endif /* ROOKIE_FOC_FRAMEWORK_CALIB_ZERO_H */