/**
  * @file  bsp_led.h
  * @brief 板载 RGB 三色灯驱动（TIM4 PWM，亮度范围 0~1000）
  */

#ifndef BSP_LED_H
#define BSP_LED_H

#ifdef __cplusplus
extern "C" {
#endif /* __cplusplus */

#include <stdint.h>

#define BSP_LED_BRIGHTNESS_MAX 1000U /*!< 单通道最大 PWM 亮度值（对应 TIM4 ARR+1） */

void Bsp_Led_Init(void);
void Bsp_Led_SetRGB(uint16_t red, uint16_t green, uint16_t blue);
void Bsp_Led_Off(void);

#ifdef __cplusplus
}
#endif /* __cplusplus */

#endif /* BSP_LED_H */
