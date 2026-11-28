//
// Created by Administrator on 2026/11/28.
//

#include "bsp_pwm.h"
#include "motor_config.h"
#include "main.h"
#include "tim.h"

static bool pwm_enabled = false;

static float ClampDuty(float d)
{
    if (d < PWM_DUTY_MIN) return PWM_DUTY_MIN;
    if (d > PWM_DUTY_MAX) return PWM_DUTY_MAX;
    return d;
}

void Bsp_PWM_Init(void)
{
    Bsp_PWM_Disable();

    uint32_t arr = __HAL_TIM_GET_AUTORELOAD(&htim1);
    uint32_t mid = arr / 2U;

    // 1. 预装 50% 中性占空比（电机端线电压为 0V）
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, mid);
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_2, mid);
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_3, mid);

    // 2. 中心对齐模式相位对齐：RCR=1 时确保更新事件(UEV)固定发生在波峰(ARR)
    //    这样 CH4(4080) 触发的 ADC 采样与下一个周期的 CCR 装载保持确定节拍
    TIM1->RCR = 1U;
    TIM1->EGR = TIM_EGR_UG;
    TIM1->SR &= ~TIM_SR_UIF;
    TIM1->CR1 = (TIM1->CR1 & ~TIM_CR1_CMS) | TIM_CR1_DIR;
    TIM1->CNT = arr;
    TIM1->CR1 = (TIM1->CR1 & ~TIM_CR1_CMS) | TIM_COUNTERMODE_CENTERALIGNED1;

    // 3. 启动 CH4(仅内部触发 ADC2) 与 CH1~3 PWM，此时门极使能引脚仍为低电平
    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_4);
    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1);
    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_2);
    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_3);
}

void Bsp_PWM_Enable(void)
{
    // 第四路预留驱动始终保持关闭
    HAL_GPIO_WritePin(PWM_D_UNUSED_GPIO_Port, PWM_D_UNUSED_Pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(DRV_D_EN_GPIO_Port, DRV_D_EN_Pin, GPIO_PIN_RESET);
    // 使能 A / B / C 三相驱动芯片
    HAL_GPIO_WritePin(DRV_A_EN_GPIO_Port, DRV_A_EN_Pin, GPIO_PIN_SET);
    HAL_GPIO_WritePin(DRV_B_EN_GPIO_Port, DRV_B_EN_Pin, GPIO_PIN_SET);
    HAL_GPIO_WritePin(DRV_C_EN_GPIO_Port, DRV_C_EN_Pin, GPIO_PIN_SET);
    pwm_enabled = true;
}

void Bsp_PWM_Disable(void)
{
    HAL_GPIO_WritePin(DRV_A_EN_GPIO_Port, DRV_A_EN_Pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(DRV_B_EN_GPIO_Port, DRV_B_EN_Pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(DRV_C_EN_GPIO_Port, DRV_C_EN_Pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(DRV_D_EN_GPIO_Port, DRV_D_EN_Pin, GPIO_PIN_RESET);
    pwm_enabled = false;
    // 关管同时将占空比复位到 50%，避免下次使能瞬间产生脉冲
    uint32_t mid = __HAL_TIM_GET_AUTORELOAD(&htim1) / 2U;
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, mid);
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_2, mid);
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_3, mid);
}

bool Bsp_PWM_IsEnabled(void)
{
    return pwm_enabled;
}

void Bsp_PWM_SetDuty(float duty_a, float duty_b, float duty_c)
{
    // 防御 NaN：若出现非数直接关管
    if (!(duty_a >= 0.0f && duty_a <= 1.0f && duty_b >= 0.0f && duty_b <= 1.0f && duty_c >= 0.0f && duty_c <= 1.0f))
    {
        Bsp_PWM_Disable();
        return;
    }

    float arr = (float)__HAL_TIM_GET_AUTORELOAD(&htim1);
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, (uint32_t)(ClampDuty(duty_a) * arr));
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_2, (uint32_t)(ClampDuty(duty_b) * arr));
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_3, (uint32_t)(ClampDuty(duty_c) * arr));
}