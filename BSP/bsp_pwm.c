/**
  * @file  bsp_pwm.c
  * @brief 三相 PWM 与门极硬件锁存驱动实现（TIM8 20 kHz 中心对齐 + U25 锁存器）
  * @note  使能、关断与占空比写入内部自带中断并发保护，上层可直接调用
  */

/* Includes */
#include "bsp_pwm.h"
#include "bsp_config.h"
#include "foc_port.h"
#include "main.h"
#include "tim.h"

/* 私有宏与变量 */
#define PWM_LATCH_DELAY_NOPS 60U /*!< U25 锁存脉宽空转次数（170 MHz 下约 1 us） */

static volatile bool pwm_enabled = false; /*!< 门极使能软件影子标志 */
static float pwm_arr = 0.0f; /*!< TIM8 自动重装值浮点缓存 */

/* 私有函数声明 */
static inline void PWM_LatchDelay(void);
static inline float PWM_ClampDuty(float duty);
static inline void PWM_SetCenterDuty(void);

/* 对外函数 */

/**
  * @brief 初始化 TIM8 三相 PWM、触发通道并对齐中心计数相位
  * @note  初始化后功率级保持锁存关断，需调用 Bsp_PWM_Enable() 释放门极
  */
void Bsp_PWM_Init(void)
{
    /* 1. 关断门极并拉低备用半桥 PWMD，确保初始化期功率级安全 */
    Bsp_PWM_Disable();
    HAL_GPIO_WritePin(PWMD_GPIO_Port, PWMD_Pin, GPIO_PIN_RESET);

    /* 2. 配置三相中点占空比与编码器/ADC 硬件触发比较点 */
    uint32_t arr = __HAL_TIM_GET_AUTORELOAD(&htim8);

    pwm_arr = (float)arr;
    PWM_SetCenterDuty();
    __HAL_TIM_SET_COMPARE(&htim8, TIM_CHANNEL_4, BSP_ENC_TRIG_CCR4);
    __HAL_TIM_SET_COMPARE(&htim8, TIM_CHANNEL_5, BSP_ADC_TRIG_CCR5);

    HAL_TIM_PWM_Start(&htim8, TIM_CHANNEL_1);
    HAL_TIM_PWM_Start(&htim8, TIM_CHANNEL_2);
    HAL_TIM_PWM_Start(&htim8, TIM_CHANNEL_3);
    HAL_TIM_PWM_Start(&htim8, TIM_CHANNEL_5); /* CH5 TRGO2 触发双 ADC 注入采样 */
    HAL_TIM_OC_Start_IT(&htim8, TIM_CHANNEL_4); /* CH4 上计数预触发编码器 SPI */

    /* 3. 停表对齐相位：CENTERALIGNED2 + RCR=1，从波谷向上启动，
       保证 CH4 仅在波峰前触发且 CCR 影子寄存器固定在波谷更新 */
    TIM8->CR1 &= ~TIM_CR1_CEN;
    TIM8->RCR = 1U;
    TIM8->EGR = TIM_EGR_UG;
    TIM8->SR = 0U;
    NVIC_ClearPendingIRQ(TIM8_CC_IRQn);

    TIM8->CR1 &= ~(TIM_CR1_CMS | TIM_CR1_DIR);
    TIM8->CNT = 0U;
    TIM8->CR1 = (TIM8->CR1 & ~TIM_CR1_CMS) | TIM_COUNTERMODE_CENTERALIGNED2;
    TIM8->CR1 |= TIM_CR1_CEN;
}

/**
  * @brief  释放 U25 硬件锁存并使能三相门极输出
  * @note   释放前强制将三相占空比置 50% 中点，回读 ERROR 确认硬件故障消除后开启 EXTI2
  * @retval true 门极使能成功；false 外部硬件故障未解除，保持关断
  */
bool Bsp_PWM_Enable(void)
{
    uint32_t key = FOC_CritEnter();

    /* 1. 屏蔽 EXTI2 防止正常切换误报故障，并将三相占空比置中点零电压 */
    EXTI->IMR1 &= ~DRV_ERROR_Pin;
    PWM_SetCenterDuty();
    HAL_GPIO_WritePin(PWMD_GPIO_Port, PWMD_Pin, GPIO_PIN_RESET);

    /* 2. 释放 PRE# 并给 CLR# 低脉冲清锁存，使门极 SD=1、ERROR=0 */
    HAL_GPIO_WritePin(DRV_PRE_GPIO_Port, DRV_PRE_Pin, GPIO_PIN_SET);
    PWM_LatchDelay();
    HAL_GPIO_WritePin(DRV_CLR_GPIO_Port, DRV_CLR_Pin, GPIO_PIN_RESET);
    PWM_LatchDelay();
    HAL_GPIO_WritePin(DRV_CLR_GPIO_Port, DRV_CLR_Pin, GPIO_PIN_SET);
    PWM_LatchDelay();

    /* 3. 回读 ERROR(PD2) 确认外部比较器故障已解除，再开放 EXTI2 硬保护 */
    if (HAL_GPIO_ReadPin(DRV_ERROR_GPIO_Port, DRV_ERROR_Pin) == GPIO_PIN_RESET)
    {
        EXTI->PR1 = DRV_ERROR_Pin;
        NVIC_ClearPendingIRQ(DRV_ERROR_EXTI_IRQn);
        EXTI->IMR1 |= DRV_ERROR_Pin;
        pwm_enabled = true;
        FOC_CritExit(key);
        return true;
    }

    Bsp_PWM_Disable();
    FOC_CritExit(key);
    return false;
}

/**
  * @brief 立即硬件锁存关断三相门极，并将比较寄存器复位至 50% 中点
  */
void Bsp_PWM_Disable(void)
{
    uint32_t key = FOC_CritEnter();

    /* 先屏蔽 EXTI2：拉低 PRE# 会将 ERROR 置高，避免触发自身故障中断 */
    EXTI->IMR1 &= ~DRV_ERROR_Pin;
    pwm_enabled = false;

    /* 拉低 PRE# 强制锁存关断门极 */
    HAL_GPIO_WritePin(DRV_CLR_GPIO_Port, DRV_CLR_Pin, GPIO_PIN_SET);
    HAL_GPIO_WritePin(DRV_PRE_GPIO_Port, DRV_PRE_Pin, GPIO_PIN_RESET);
    PWM_LatchDelay();

    /* 清除本次主动关断产生的挂起位，并回中比较寄存器 */
    EXTI->PR1 = DRV_ERROR_Pin;
    NVIC_ClearPendingIRQ(DRV_ERROR_EXTI_IRQn);
    PWM_SetCenterDuty();

    FOC_CritExit(key);
}

/**
  * @brief  查询当前门极硬件使能状态
  * @retval true 功率级已使能；false 功率级已关断
  */
bool Bsp_PWM_IsEnabled(void)
{
    return pwm_enabled;
}

/**
  * @brief  安全写入三相占空比（底层最终物理安全阀）
  * @param  duty_a A 相占空比 [0.0f, 1.0f]
  * @param  duty_b B 相占空比 [0.0f, 1.0f]
  * @param  duty_c C 相占空比 [0.0f, 1.0f]
  * @note   任一通道为 NaN/Inf/越界时立即硬关断功率级；已关断态静默忽略写入
  * @retval true 占空比合法；false 检测到非法占空比并已强制关断功率级
  */
bool Bsp_PWM_SetDuty(float duty_a, float duty_b, float duty_c)
{
    /* NaN 安全边界检查：正向有效区间取反确保 NaN 必然被拦截 */
    if (!(duty_a >= 0.0f && duty_a <= 1.0f &&
          duty_b >= 0.0f && duty_b <= 1.0f &&
          duty_c >= 0.0f && duty_c <= 1.0f))
    {
        Bsp_PWM_Disable();
        return false;
    }

    /* 限幅与换算放在临界区外，最小化全局中断屏蔽窗口 */
    uint32_t ccr1 = (uint32_t)(PWM_ClampDuty(duty_a) * pwm_arr);
    uint32_t ccr2 = (uint32_t)(PWM_ClampDuty(duty_b) * pwm_arr);
    uint32_t ccr3 = (uint32_t)(PWM_ClampDuty(duty_c) * pwm_arr);

    /* 短临界区原子门控：已被高优先级故障关断时不再覆盖 CCR */
    uint32_t key = FOC_CritEnter();

    if (pwm_enabled)
    {
        TIM8->CCR1 = ccr1;
        TIM8->CCR2 = ccr2;
        TIM8->CCR3 = ccr3;
    }

    FOC_CritExit(key);
    return true;
}

/* 私有函数实现 */

/* U25 锁存器时序延时（约 1 us） */
static inline void PWM_LatchDelay(void)
{
    for (volatile uint32_t i = 0U; i < PWM_LATCH_DELAY_NOPS; ++i)
    {
        __NOP();
    }
}

/* 将单相占空比限幅至低边采样安全窗口 [BSP_PWM_DUTY_MIN, BSP_PWM_DUTY_MAX] */
static inline float PWM_ClampDuty(float duty)
{
    if (duty < BSP_PWM_DUTY_MIN)
    {
        return BSP_PWM_DUTY_MIN;
    }

    if (duty > BSP_PWM_DUTY_MAX)
    {
        return BSP_PWM_DUTY_MAX;
    }

    return duty;
}

/* 将三相比较寄存器置为 50% 零电压中点 */
static inline void PWM_SetCenterDuty(void)
{
    uint32_t mid_ccr = __HAL_TIM_GET_AUTORELOAD(&htim8) / 2U;

    __HAL_TIM_SET_COMPARE(&htim8, TIM_CHANNEL_1, mid_ccr);
    __HAL_TIM_SET_COMPARE(&htim8, TIM_CHANNEL_2, mid_ccr);
    __HAL_TIM_SET_COMPARE(&htim8, TIM_CHANNEL_3, mid_ccr);
}
