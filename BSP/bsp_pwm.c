/**
  ******************************************************************************
  * @file    bsp_pwm.c
  * @brief   三相 PWM 板级驱动实现（TIM1 中心对齐模式）。
  * @note    门极使能引脚与 PWM 波形分离：初始化后波形常开、驱动常关，
  *          使能/关断只操作 GPIO，避免波形重启带来的相位抖动。
  * @note    板级寄存器驱动黑盒：新手入门无需深究内部寄存器，直接调用对外 API 即可。
  ******************************************************************************
  */

/* Includes ------------------------------------------------------------------*/
#include "bsp_pwm.h"
#include "motor_config.h"
#include "main.h"
#include "tim.h"

/* Private variables ---------------------------------------------------------*/
static volatile bool pwm_enabled = false; /*!< 门极驱动使能标志 */
static float pwm_arr = 0.0f; /*!< TIM1 自动重装值缓存，占空比→CCR 换算用 */

/* Private function prototypes -----------------------------------------------*/
static float ClampDuty(float d);

/* Private functions ---------------------------------------------------------*/
/**
  * @brief  占空比钳位到 [PWM_DUTY_MIN, PWM_DUTY_MAX]。
  * @param  d 输入占空比
  * @retval 钳位后的占空比
  */
static inline float ClampDuty(float d)
{
    if (d < PWM_DUTY_MIN)
    {
        return PWM_DUTY_MIN;
    }

    if (d > PWM_DUTY_MAX)
    {
        return PWM_DUTY_MAX;
    }

    return d;
}

/* Exported functions --------------------------------------------------------*/

/**
  * @brief  初始化 TIM1 三相 PWM 及 CH4 ADC 触发（驱动引脚保持关闭）。
  * @retval None
  */
void Bsp_PWM_Init(void)
{
    Bsp_PWM_Disable();

    uint32_t arr = __HAL_TIM_GET_AUTORELOAD(&htim1);
    uint32_t mid = arr / 2U;
    pwm_arr = (float)arr;

    /* 1. 预装 50% 中性占空比（电机端线电压为 0V） */
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, mid);
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_2, mid);
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_3, mid);

    /* 2. 中心对齐模式相位对齐：RCR=1 时确保更新事件(UEV)固定发生在波峰(ARR)，
          这样 CH4(4080) 触发的 ADC 采样与下一个周期的 CCR 装载保持确定节拍 */
    TIM1->RCR = 1U;
    TIM1->EGR = TIM_EGR_UG;
    TIM1->SR &= ~TIM_SR_UIF;
    TIM1->CR1 = (TIM1->CR1 & ~TIM_CR1_CMS) | TIM_CR1_DIR;
    TIM1->CNT = arr;
    TIM1->CR1 = (TIM1->CR1 & ~TIM_CR1_CMS) | TIM_COUNTERMODE_CENTERALIGNED1;

    /* 3. 启动 CH4(仅内部触发 ADC2) 与 CH1~3 PWM，此时门极使能引脚仍为低电平 */
    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_4);
    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1);
    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_2);
    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_3);
}

/**
  * @brief  打开 ABC 三相门极驱动使能（始终保持 D 相关闭）。
  * @retval None
  */
void Bsp_PWM_Enable(void)
{
    /* 第四路预留驱动始终保持关闭 */
    HAL_GPIO_WritePin(PWM_D_UNUSED_GPIO_Port, PWM_D_UNUSED_Pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(DRV_D_EN_GPIO_Port, DRV_D_EN_Pin, GPIO_PIN_RESET);

    /* 使能 A / B / C 三相驱动芯片 */
    HAL_GPIO_WritePin(DRV_A_EN_GPIO_Port, DRV_A_EN_Pin, GPIO_PIN_SET);
    HAL_GPIO_WritePin(DRV_B_EN_GPIO_Port, DRV_B_EN_Pin, GPIO_PIN_SET);
    HAL_GPIO_WritePin(DRV_C_EN_GPIO_Port, DRV_C_EN_Pin, GPIO_PIN_SET);
    pwm_enabled = true;
}

/**
  * @brief  立即关闭所有门极驱动使能，并回到 50% 中性占空比。
  * @retval None
  */
void Bsp_PWM_Disable(void)
{
    HAL_GPIO_WritePin(DRV_A_EN_GPIO_Port, DRV_A_EN_Pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(DRV_B_EN_GPIO_Port, DRV_B_EN_Pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(DRV_C_EN_GPIO_Port, DRV_C_EN_Pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(DRV_D_EN_GPIO_Port, DRV_D_EN_Pin, GPIO_PIN_RESET);
    pwm_enabled = false;

    /* 关管同时将占空比复位到 50%，避免下次使能瞬间产生脉冲 */
    uint32_t mid = __HAL_TIM_GET_AUTORELOAD(&htim1) / 2U;
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, mid);
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_2, mid);
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_3, mid);
}

/**
  * @brief  查询门极驱动是否已使能。
  * @retval true  已使能
  * @retval false 已关断
  */
bool Bsp_PWM_IsEnabled(void)
{
    return pwm_enabled;
}

/**
  * @brief  写入三相占空比（自动钳位到 [PWM_DUTY_MIN, PWM_DUTY_MAX]）。
  * @param  duty_a A 相占空比（0~1）
  * @param  duty_b B 相占空比（0~1）
  * @param  duty_c C 相占空比（0~1）
  * @retval None
  */
void Bsp_PWM_SetDuty(float duty_a, float duty_b, float duty_c)
{
    /* 保留 NaN、Inf 及非法占空比保护 */
    if (!(duty_a >= 0.0f && duty_a <= 1.0f && duty_b >= 0.0f && duty_b <= 1.0f && duty_c >= 0.0f && duty_c <= 1.0f))
    {
        Bsp_PWM_Disable();
        return;
    }

    float arr = pwm_arr;
    TIM1->CCR1 = (uint32_t)(ClampDuty(duty_a) * arr);
    TIM1->CCR2 = (uint32_t)(ClampDuty(duty_b) * arr);
    TIM1->CCR3 = (uint32_t)(ClampDuty(duty_c) * arr);
}