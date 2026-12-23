/**
  * @file bsp_led.c
  * @brief 板载 RGB 三色状态灯 PWM 调光驱动（TIM4：CH4 = 红、CH2 = 绿、CH1 = 蓝）
  * @note TIM4 自动重装载值 ARR = 1000，比较值 CCR ∈ [0, 1000] 线性对应 0% ~ 100% 占空比亮度。
  */

/* Includes */
#include "bsp_led.h"
#include "tim.h"

/* 私有函数声明 */
static inline uint16_t LED_ClampBrightness(uint16_t val);

/* 对外函数 */

/**
  * @brief 启动 TIM4 三通道 PWM 并默认熄灭 RGB 状态灯
  */
void Bsp_LED_Init(void)
{
    /* 先将三路比较值预清零再开启 PWM 输出，避免上电瞬间 LED 闪亮一下 */
    Bsp_LED_Off();
    HAL_TIM_PWM_Start(&htim4, TIM_CHANNEL_1);
    HAL_TIM_PWM_Start(&htim4, TIM_CHANNEL_2);
    HAL_TIM_PWM_Start(&htim4, TIM_CHANNEL_4);
}

/**
  * @brief 设置 RGB 三色灯各通道亮度
  * @param red 红通道亮度 [0, BSP_LED_BRIGHTNESS_MAX]（对应 TIM4_CH4）
  * @param green 绿通道亮度 [0, BSP_LED_BRIGHTNESS_MAX]（对应 TIM4_CH2）
  * @param blue 蓝通道亮度 [0, BSP_LED_BRIGHTNESS_MAX]（对应 TIM4_CH1）
  */
void Bsp_LED_SetRGB(uint16_t red, uint16_t green, uint16_t blue)
{
    __HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_4, LED_ClampBrightness(red));
    __HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_2, LED_ClampBrightness(green));
    __HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_1, LED_ClampBrightness(blue));
}

/**
  * @brief 熄灭 RGB 三色状态灯
  */
void Bsp_LED_Off(void)
{
    Bsp_LED_SetRGB(0U, 0U, 0U);
}

/* 私有函数实现 */

/* 将亮度值限幅到 [0, BSP_LED_BRIGHTNESS_MAX]，避免比较值超过定时器 ARR */
static inline uint16_t LED_ClampBrightness(uint16_t val)
{
    if (val > BSP_LED_BRIGHTNESS_MAX)
    {
        return BSP_LED_BRIGHTNESS_MAX;
    }

    return val;
}
