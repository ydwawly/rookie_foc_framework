//
// Created by Administrator on 2026/11/28.
//

#ifndef ROOKIE_FOC_FRAMEWORK_BSP_PWM_H
#define ROOKIE_FOC_FRAMEWORK_BSP_PWM_H

#include <stdbool.h>

/** @brief 初始化 TIM1 三相 PWM 及 CH4 ADC 触发（驱动引脚保持关闭）。 */
void Bsp_PWM_Init(void);
/** @brief 打开 ABC 三相门极驱动使能（始终保持 D 相关闭）。 */
void Bsp_PWM_Enable(void);
/** @brief 立即关闭所有门极驱动使能，并回到 50% 中性占空比。 */
void Bsp_PWM_Disable(void);
/** @brief 查询门极驱动是否已使能。 */
bool Bsp_PWM_IsEnabled(void);
/** @brief 写入三相占空比（自动钳位到 [PWM_DUTY_MIN, PWM_DUTY_MAX]）。 */
void Bsp_PWM_SetDuty(float duty_a, float duty_b, float duty_c);

#endif //ROOKIE_FOC_FRAMEWORK_BSP_PWM_H