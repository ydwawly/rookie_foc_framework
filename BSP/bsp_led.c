/**
  * @file  bsp_led.c
  * @brief 板载 RGB 三色灯驱动实现（TIM4: CH4=R, CH2=G, CH1=B）
  */

/* Includes */
#include "bsp_led.h"
#include "tim.h"

/* 私有函数声明 */
static inline uint16_t LED_ClampBrightness(uint16_t val);

/* 对外函数 */

/**
  * @brief 启动 TIM4 三通道 PWM 并默认熄灭 RGB 灯
  */
void Bsp_LED_Init(void)
{
    Bsp_LED_Off();
    HAL_TIM_PWM_Start(&htim4, TIM_CHANNEL_1);
    HAL_TIM_PWM_Start(&htim4, TIM_CHANNEL_2);
    HAL_TIM_PWM_Start(&htim4, TIM_CHANNEL_4);
}

/**
  * @brief 设置 RGB 三色灯亮度
  * @param red 红通道亮度 (0~1000)
  * @param green 绿通道亮度 (0~1000)
  * @param blue 蓝通道亮度 (0~1000)
  */
void Bsp_LED_SetRGB(uint16_t red, uint16_t green, uint16_t blue)
{
    __HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_4, LED_ClampBrightness(red));
    __HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_2, LED_ClampBrightness(green));
    __HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_1, LED_ClampBrightness(blue));
}

/**
  * @brief 熄灭 RGB 三色灯
  */
void Bsp_LED_Off(void)
{
    Bsp_LED_SetRGB(0U, 0U, 0U);
}

/* 私有函数实现 */

/* 将输入亮度限幅到 [0, BSP_LED_BRIGHTNESS_MAX] */
static inline uint16_t LED_ClampBrightness(uint16_t val)
{
    if (val > BSP_LED_BRIGHTNESS_MAX)
    {
        return BSP_LED_BRIGHTNESS_MAX;
    }

    return val;
}
