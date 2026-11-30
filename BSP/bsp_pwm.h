/**
  ******************************************************************************
  * @file    bsp_pwm.h
  * @brief   三相 PWM 板级驱动对外接口（TIM1 中心对齐 + CH4 ADC 触发）。
  *          门极使能与 PWM 波形分离管理：
  *           + 初始化：预装 50% 中性占空比，相位对齐，驱动保持关闭
  *           + 使能/关断：ABC 三相门极控制（D 相始终关闭）
  *           + 占空比写入：NaN 防御 + 自动钳位
  ******************************************************************************
  */

/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef ROOKIE_FOC_FRAMEWORK_BSP_PWM_H
#define ROOKIE_FOC_FRAMEWORK_BSP_PWM_H

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include <stdbool.h>

/* Exported functions --------------------------------------------------------*/
/** @defgroup BSP_PWM_Exported_Functions PWM 板级驱动对外接口
  * @brief    函数详细说明见 bsp_pwm.c 定义处
  * @{
  */
void Bsp_PWM_Init(void);
void Bsp_PWM_Enable(void);
void Bsp_PWM_Disable(void);
bool Bsp_PWM_IsEnabled(void);
void Bsp_PWM_SetDuty(float duty_a, float duty_b, float duty_c);
/**
  * @}
  */

#ifdef __cplusplus
}
#endif

#endif /* ROOKIE_FOC_FRAMEWORK_BSP_PWM_H */