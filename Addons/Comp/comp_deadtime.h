/**
  ******************************************************************************
  * @file    comp_deadtime.h
  * @brief   逆变器死区电压补偿对外接口。
  *          根据相电流极性向 αβ 电压指令叠加等效死区压降补偿矢量：
  *           + 闭环：用电流给定反 Park 判极性（无噪声、无相移）
  *           + 开环：旋转坐标系 dq 电流低通后反 Park 判极性
  ******************************************************************************
  */

/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef ROOKIE_FOC_FRAMEWORK_COMP_DEADTIME_H
#define ROOKIE_FOC_FRAMEWORK_COMP_DEADTIME_H

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include "motor.h"

/* Exported functions --------------------------------------------------------*/
/** @defgroup COMP_DEADTIME_Exported_Functions 死区补偿对外接口
  * @brief    函数详细说明见 comp_deadtime.c 定义处
  * @{
  */
void CompDeadtime_Reset(void);
float CompDeadtime_SmoothSign(float current);
void CompDeadtime_Apply(const Motor_t *m, float id_ref, float iq_ref, float sin_t, float cos_t, float *u_alpha, float *u_beta);
/**
  * @}
  */

#ifdef __cplusplus
}
#endif

#endif /* ROOKIE_FOC_FRAMEWORK_COMP_DEADTIME_H */
