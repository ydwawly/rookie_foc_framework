/**
  ******************************************************************************
  * @file    comp_motor.h
  * @brief   电机补偿模块对外接口（三个独立补偿槽位，按需开启）。
  *           + 槽位 1（20kHz）：编码器 1+2 阶谐波线性化（偏心/椭圆度）
  *           + 槽位 2（1kHz）：测速专用高阶谐波修正（如 36 阶误差）
  *           + 槽位 3（1kHz）：库仑摩擦 + 齿槽转矩查表电流前馈
  ******************************************************************************
  */

/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef ROOKIE_FOC_FRAMEWORK_COMP_MOTOR_H
#define ROOKIE_FOC_FRAMEWORK_COMP_MOTOR_H

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include "motor.h"

/* Exported functions --------------------------------------------------------*/
/** @defgroup COMP_MOTOR_Exported_Functions 电机补偿对外接口
  * @brief    函数详细说明见 comp_motor.c 定义处
  * @{
  */
void CompMotor_Init(void);
void CompMotor_Reset(void);
float CompMotor_LinearizeAngle(float mech_angle);
float CompMotor_FilterSpeed(float mech_angle, float base_rpm, float target_rpm);
float CompMotor_GetSpeedIqFF(const Motor_t *m);
/**
  * @}
  */

#ifdef __cplusplus
}
#endif

#endif /* ROOKIE_FOC_FRAMEWORK_COMP_MOTOR_H */