/**
  * @file  bsp_pwm.h
  * @brief 三相 PWM 与门极硬件锁存驱动（TIM8 20 kHz 中心对齐 + U25 硬件锁存）
  */

#ifndef BSP_PWM_H
#define BSP_PWM_H

#ifdef __cplusplus
extern "C" {
#endif /* __cplusplus */

#include <stdbool.h>

void Bsp_PWM_Init(void);
bool Bsp_PWM_Enable(void);
void Bsp_PWM_Disable(void);
bool Bsp_PWM_IsEnabled(void);
bool Bsp_PWM_SetDuty(float duty_a, float duty_b, float duty_c);

#ifdef __cplusplus
}
#endif /* __cplusplus */

#endif /* BSP_PWM_H */
