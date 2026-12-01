/**
  ******************************************************************************
  * @file    ctrl_current.h
  * @brief   电流环解耦与反电动势前馈对外接口。
  *          在 20kHz 电流闭环中输出 d/q 轴前馈电压：
  *           + d 轴：ud_ff = -ωe * Lq * iq_ref
  *           + q 轴：uq_ff = +ωe * (Ld * id_ref + ψf)
  * @note    仅在正常闭环运行态生效；校准与开环模式下输出恒为 0，
  *          保证磁链辨识（含错误初值起步）不受影响。
  ******************************************************************************
  */

/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef ROOKIE_FOC_FRAMEWORK_CTRL_CURRENT_H
#define ROOKIE_FOC_FRAMEWORK_CTRL_CURRENT_H

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include "motor.h"

/* Exported functions --------------------------------------------------------*/
/** @defgroup CTRL_CURRENT_Exported_Functions 电流环解耦对外接口
  * @brief    函数详细说明见 ctrl_current.c 定义处
  * @{
  */
void CtrlCurrent_GetDecoupleFF(const Motor_t *m, float id_ref, float iq_ref, float *ud_ff, float *uq_ff);
/**
  * @}
  */

#ifdef __cplusplus
}
#endif

#endif /* ROOKIE_FOC_FRAMEWORK_CTRL_CURRENT_H */