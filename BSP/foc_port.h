/**
  * @file  foc_port.h
  * @brief MCU 平台原语层（可嵌套临界区、内存屏障与硬件 CORDIC 三角加速）
  * @note  移植到其他 MCU 或脱离硬件做单元测试时，仅需替换本文件
  */

#ifndef FOC_PORT_H
#define FOC_PORT_H

#ifdef __cplusplus
extern "C" {
#endif /* __cplusplus */

#include <stdint.h>

#if defined(USE_HAL_DRIVER)
#include "stm32g4xx_hal.h"
#endif /* USE_HAL_DRIVER */

/* 可嵌套临界区与数据内存屏障 */
#if defined(USE_HAL_DRIVER)

/**
  * @brief  进入临界区：保存当前中断屏蔽状态后关闭全局中断
  * @retval 进入前的 PRIMASK 值，供 FOC_CritExit 恢复
  */
static inline uint32_t FOC_CritEnter(void)
{
    uint32_t primask = __get_PRIMASK();

    __disable_irq();
    return primask;
}

/**
  * @brief 退出临界区：恢复进入前记录的中断屏蔽状态
  * @param primask FOC_CritEnter 返回的 PRIMASK 值
  */
static inline void FOC_CritExit(uint32_t primask)
{
    __set_PRIMASK(primask);
}

/**
  * @brief 数据内存屏障：保证此前的内存访问先于后续指令完成
  */
static inline void FOC_DMB(void)
{
    __DMB();
}

#else

/**
  * @brief  脱离硬件环境的临界区空实现
  * @retval 固定返回 0U
  */
static inline uint32_t FOC_CritEnter(void)
{
    return 0U;
}

/**
  * @brief 脱离硬件环境的临界区退出空实现
  * @param primask 未使用
  */
static inline void FOC_CritExit(uint32_t primask)
{
    (void)primask;
}

/**
  * @brief 脱离硬件环境的内存屏障空实现
  */
static inline void FOC_DMB(void)
{
}

#endif /* USE_HAL_DRIVER */

/* 硬件正余弦加速（STM32G4 CORDIC，输入角度须已归一化到 [0, 2π)） */
#if defined(USE_HAL_DRIVER) && defined(CORDIC)

#define FOC_PORT_HAS_HW_SINCOS 1U /*!< 使能硬件 CORDIC 正余弦加速 */
#define FOC_PORT_INV_PI 0.31830988618f /*!< 1/π，用于弧度映射至 [-1, 1) */
#define FOC_PORT_Q31_IN 2147483648.0f /*!< 归一化值转 Q1.31 缩放因子 (2^31) */
#define FOC_PORT_Q31_OUT 4.656612873e-10f /*!< Q1.31 输出转浮点缩放因子 (2^-31) */

/**
  * @brief 初始化 CORDIC 外设：预置模长 m = 1.0 后切入 Cosine 单输入双输出模式
  */
static inline void FOC_Port_MathInit(void)
{
    /* 预置模长 1.0 (0x7FFFFFFF)，避免软复位后残留非单位模长 */
    CORDIC->CSR = (6U << CORDIC_CSR_PRECISION_Pos) | CORDIC_CSR_NRES | CORDIC_CSR_NARGS;
    CORDIC->WDATA = 0U;
    CORDIC->WDATA = 0x7FFFFFFFU;
    (void)CORDIC->RDATA;
    (void)CORDIC->RDATA;

    /* 运行模式：Cosine(FUNC=0)，24 次迭代 (6 周期)，单输入双输出 (cos, sin) */
    CORDIC->CSR = (6U << CORDIC_CSR_PRECISION_Pos) | CORDIC_CSR_NRES;
}

/**
  * @brief 硬件计算已归一化角度的正余弦（跨中断可重入）
  * @param theta_rad 已归一化到 [0, 2π) 的角度 (rad)
  * @param sin_out 正弦输出指针
  * @param cos_out 余弦输出指针
  */
static inline void FOC_Port_SinCosWrapped(float theta_rad, float *sin_out, float *cos_out)
{
    /* 将 [0, 2π) 映射为 [-1, 1) 对应的 Q1.31 输入 */
    float norm = theta_rad * FOC_PORT_INV_PI;

    if (norm >= 1.0f)
    {
        norm -= 2.0f;
    }

    int32_t arg_q31 = (int32_t)(norm * FOC_PORT_Q31_IN);

    /* 临界区仅包 3 条寄存器访问（约 60 ns），硬件自动插入等待周期 */
    uint32_t irq = FOC_CritEnter();

    CORDIC->WDATA = (uint32_t)arg_q31;
    int32_t cos_q31 = (int32_t)CORDIC->RDATA;
    int32_t sin_q31 = (int32_t)CORDIC->RDATA;
    FOC_CritExit(irq);

    *cos_out = (float)cos_q31 * FOC_PORT_Q31_OUT;
    *sin_out = (float)sin_q31 * FOC_PORT_Q31_OUT;
}

#else

#include <math.h>

#define FOC_PORT_HAS_HW_SINCOS 0U /*!< 无硬件 CORDIC，退化为标准库正余弦 */

/**
  * @brief 无硬件 CORDIC 时的数学初始化空实现
  */
static inline void FOC_Port_MathInit(void)
{
}

/**
  * @brief 软件兜底计算正余弦
  * @param theta_rad 角度 (rad)
  * @param sin_out 正弦输出指针
  * @param cos_out 余弦输出指针
  */
static inline void FOC_Port_SinCosWrapped(float theta_rad, float *sin_out, float *cos_out)
{
    *sin_out = sinf(theta_rad);
    *cos_out = cosf(theta_rad);
}

#endif /* USE_HAL_DRIVER && CORDIC */

#ifdef __cplusplus
}
#endif /* __cplusplus */

#endif /* FOC_PORT_H */
