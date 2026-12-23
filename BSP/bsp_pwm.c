/**
  * @file bsp_pwm.c
  * @brief 三相 PWM 与门极硬件锁存驱动实现（TIM8 20 kHz 中心对齐 + U25 锁存器）
  * @note 硬件安全机制：
  *       1. 板载 U25 锁存器将硬件过流/过压比较器与软件 PRE#/CLR# 汇接控制门极，任一故障直接硬件级关管；
  *       2. Bsp_PWM_Enable / Disable / SetDuty 内部均自带短临界区并发保护，防止主循环与 20 kHz 中断抢占冲突。
  */

/* Includes */
#include "bsp_pwm.h"
#include "bsp_config.h"
#include "foc_port.h"
#include "main.h"
#include "tim.h"

/* 私有宏与变量 */
#define PWM_LATCH_DELAY_NOPS 60U /*!< U25 硬件锁存器脉宽空转次数（170 MHz 下约 1 µs） */

static volatile bool pwm_enabled = false; /*!< 门极使能软件影子标志（在临界区内与硬件引脚同步维护） */
static float pwm_arr = 0.0f; /*!< TIM8 自动重装值 ARR 的浮点缓存，避免快环重复整型转浮点 */

/* 私有函数声明 */
static inline void PWM_LatchDelay(void);
static inline float PWM_ClampDuty(float duty);
static inline void PWM_SetCenterDuty(void);

/* 对外函数 */

/**
  * @brief 初始化 TIM8 三相 PWM、触发通道并严格对齐中心计数相位
  * @note 初始化完成后 20 kHz 载波与 ADC/编码器硬件触发即开始工作，但门极保持锁存关断，
  *       需显式调用 Bsp_PWM_Enable() 才能释放三相功率级。
  */
void Bsp_PWM_Init(void)
{
    /* 1. 先强制关断门极并拉低备用第四半桥 PWMD，确保初始化全过程三相桥无输出 */
    Bsp_PWM_Disable();
    HAL_GPIO_WritePin(PWMD_GPIO_Port, PWMD_Pin, GPIO_PIN_RESET);

    /* 2. 配置三相 50% 中点零电压占空比，以及编码器预触发（CH4）与 ADC 触发（CH5）比较点 */
    uint32_t arr = __HAL_TIM_GET_AUTORELOAD(&htim8);

    pwm_arr = (float)arr;
    PWM_SetCenterDuty();
    __HAL_TIM_SET_COMPARE(&htim8, TIM_CHANNEL_4, BSP_ENC_TRIG_CCR4);
    __HAL_TIM_SET_COMPARE(&htim8, TIM_CHANNEL_5, BSP_ADC_TRIG_CCR5);

    HAL_TIM_PWM_Start(&htim8, TIM_CHANNEL_1);
    HAL_TIM_PWM_Start(&htim8, TIM_CHANNEL_2);
    HAL_TIM_PWM_Start(&htim8, TIM_CHANNEL_3);
    HAL_TIM_PWM_Start(&htim8, TIM_CHANNEL_5); /* CH5 TRGO2 在下降沿波峰附近触发双 ADC 同步注入采样 */
    HAL_TIM_OC_Start_IT(&htim8, TIM_CHANNEL_4); /* CH4 上计数中断在波峰前约 8.5 µs 预触发编码器 SPI */

    /*
     * 3. 停表强对齐中心计数相位（关键 1.0T 延时保证）：
     *    - CENTERALIGNED2 使 CH4 比较中断仅在上计数段（波峰前）触发一次；
     *    - RCR = 1 配合从 CNT = 0（波谷）向上启动，确保 UEV 更新事件严格固定在波谷发生，
     *      从而让波峰中断算出的新 CCR1/2/3 在 25 µs 后的波谷立刻装载生效，将控制延时压缩到 1.0T。
     */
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
  * @brief 释放 U25 硬件锁存并使能三相门极输出
  * @note 释放前强制将三相占空比回中（零线电压），发完清锁存脉冲后必须回读 ERROR 确认硬件故障已消除，
  *       最后才重新开放 EXTI2 硬件故障中断。
  * @retval true 门极使能成功；false 外部硬件比较器故障未解除，自动退回关断态
  */
bool Bsp_PWM_Enable(void)
{
    uint32_t irq = FOC_CritEnter();

    /* 1. 屏蔽 EXTI2 防止正常释放锁存期间毛刺误触发，并将三相占空比置 50% 中点零电压 */
    EXTI->IMR1 &= ~DRV_ERROR_Pin;
    PWM_SetCenterDuty();
    HAL_GPIO_WritePin(PWMD_GPIO_Port, PWMD_Pin, GPIO_PIN_RESET);

    /* 2. 按 U25 锁存器时序释放 PRE# 并给 CLR# 约 1 µs 低脉冲清锁存，使门极 SD=1、ERROR=0 */
    HAL_GPIO_WritePin(DRV_PRE_GPIO_Port, DRV_PRE_Pin, GPIO_PIN_SET);
    PWM_LatchDelay();
    HAL_GPIO_WritePin(DRV_CLR_GPIO_Port, DRV_CLR_Pin, GPIO_PIN_RESET);
    PWM_LatchDelay();
    HAL_GPIO_WritePin(DRV_CLR_GPIO_Port, DRV_CLR_Pin, GPIO_PIN_SET);
    PWM_LatchDelay();

    /* 3. 回读 ERROR(PD2) 为低电平确认硬件故障真正解除后，清挂起并开放 EXTI2 硬保护 */
    if (HAL_GPIO_ReadPin(DRV_ERROR_GPIO_Port, DRV_ERROR_Pin) == GPIO_PIN_RESET)
    {
        EXTI->PR1 = DRV_ERROR_Pin;
        NVIC_ClearPendingIRQ(DRV_ERROR_EXTI_IRQn);
        EXTI->IMR1 |= DRV_ERROR_Pin;
        pwm_enabled = true;
        FOC_CritExit(irq);
        return true;
    }

    /* 外部比较器仍报故障，立刻重新拉低 PRE# 维持安全关断 */
    Bsp_PWM_Disable();
    FOC_CritExit(irq);
    return false;
}

/**
  * @brief 立即硬件锁存关断三相门极，并将比较寄存器复位至 50% 中点
  * @note 可在任意上下文（主循环、快环、故障回调）安全重入调用
  */
void Bsp_PWM_Disable(void)
{
    uint32_t irq = FOC_CritEnter();

    /* 先屏蔽 EXTI2：软件主动拉低 PRE# 会令 ERROR 变高，须避免误触发自身硬件故障中断 */
    EXTI->IMR1 &= ~DRV_ERROR_Pin;
    pwm_enabled = false;

    /* 拉低 PRE# 强制 U25 锁存关断六路驱动门极 */
    HAL_GPIO_WritePin(DRV_CLR_GPIO_Port, DRV_CLR_Pin, GPIO_PIN_SET);
    HAL_GPIO_WritePin(DRV_PRE_GPIO_Port, DRV_PRE_Pin, GPIO_PIN_RESET);
    PWM_LatchDelay();

    /* 清除本次主动关断在 EXTI 留下的挂起位，并把三相 CCR 回中至 50% 零电压 */
    EXTI->PR1 = DRV_ERROR_Pin;
    NVIC_ClearPendingIRQ(DRV_ERROR_EXTI_IRQn);
    PWM_SetCenterDuty();

    FOC_CritExit(irq);
}

/**
  * @brief 查询当前门极硬件使能状态
  * @retval true 功率级已使能输出；false 功率级已关断
  */
bool Bsp_PWM_IsEnabled(void)
{
    return pwm_enabled;
}

/**
  * @brief 安全写入三相占空比（底层最终物理安全阀）
  * @param duty_a A 相占空比 [0.0f, 1.0f]
  * @param duty_b B 相占空比 [0.0f, 1.0f]
  * @param duty_c C 相占空比 [0.0f, 1.0f]
  * @note 任一通道为 NaN / Inf / 越界时立即硬关断功率级；已关断态下静默忽略写入
  * @retval true 占空比合法；false 检测到非法占空比并已强制关断功率级
  */
bool Bsp_PWM_SetDuty(float duty_a, float duty_b, float duty_c)
{
    /* 1. NaN 安全边界检查：正向有效区间取反确保 NaN 必然触发硬关管 */
    if (!(duty_a >= 0.0f && duty_a <= 1.0f &&
          duty_b >= 0.0f && duty_b <= 1.0f &&
          duty_c >= 0.0f && duty_c <= 1.0f))
    {
        Bsp_PWM_Disable();
        return false;
    }

    /* 2. 在临界区外完成低边采样窗限幅与 CCR 换算，将全局关中断窗口压到最短 */
    uint32_t ccr1 = (uint32_t)(PWM_ClampDuty(duty_a) * pwm_arr);
    uint32_t ccr2 = (uint32_t)(PWM_ClampDuty(duty_b) * pwm_arr);
    uint32_t ccr3 = (uint32_t)(PWM_ClampDuty(duty_c) * pwm_arr);

    /* 3. 短临界区原子门控：若本拍中途已被 EXTI2 硬故障关管，绝不再覆写 CCR1/2/3 */
    uint32_t irq = FOC_CritEnter();

    if (pwm_enabled)
    {
        TIM8->CCR1 = ccr1;
        TIM8->CCR2 = ccr2;
        TIM8->CCR3 = ccr3;
    }

    FOC_CritExit(irq);
    return true;
}

/* 私有函数实现 */

/* U25 锁存器最小脉宽延时（170 MHz 下约 1 µs，volatile 防编译器优化消除循环） */
static inline void PWM_LatchDelay(void)
{
    for (volatile uint32_t i = 0U; i < PWM_LATCH_DELAY_NOPS; ++i)
    {
        __NOP();
    }
}

/* 将单相占空比限幅至低边采样安全窗口 [BSP_PWM_DUTY_MIN, BSP_PWM_DUTY_MAX]，确保波峰下管导通足够久 */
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

/* 将三相比较寄存器统一置为 50% 零线电压中点（三相电平相同，绕组压差为 0 V） */
static inline void PWM_SetCenterDuty(void)
{
    uint32_t mid_ccr = __HAL_TIM_GET_AUTORELOAD(&htim8) / 2U;

    __HAL_TIM_SET_COMPARE(&htim8, TIM_CHANNEL_1, mid_ccr);
    __HAL_TIM_SET_COMPARE(&htim8, TIM_CHANNEL_2, mid_ccr);
    __HAL_TIM_SET_COMPARE(&htim8, TIM_CHANNEL_3, mid_ccr);
}
