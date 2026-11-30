/**
  ******************************************************************************
  * @file    foc_port.h
  * @brief   FOC 底层硬件移植原语（临界区与内存屏障）。
  *          将算法层与插件层同具体 MCU 头文件解耦；
  *          更换芯片平台时只需修改本文件，在宿主机单线程仿真时自动退化为空桩。
  ******************************************************************************
  */

/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef ROOKIE_FOC_FRAMEWORK_FOC_PORT_H
#define ROOKIE_FOC_FRAMEWORK_FOC_PORT_H

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include <stdint.h>

#if defined(USE_HAL_DRIVER)

#include "stm32g4xx_hal.h"

/* Exported functions (Cortex-M 硬件实现) -------------------------------------*/
/**
  * @brief  进入临界区：保存当前中断屏蔽状态并关闭可屏蔽中断。
  * @retval 进入前的 PRIMASK 值，配对传给 FOC_CritExit()
  */
static inline uint32_t FOC_CritEnter(void)
{
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    return primask;
}

/**
  * @brief  退出临界区：恢复进入前的中断屏蔽状态。
  * @param  key FOC_CritEnter() 返回的状态字
  * @retval None
  */
static inline void FOC_CritExit(uint32_t key)
{
    __set_PRIMASK(key);
}

/**
  * @brief  数据内存屏障：保证前后内存读写对中断与主循环按序可见。
  * @retval None
  */
static inline void FOC_DMB(void)
{
    __DMB();
}

#else

/* Exported functions (宿主机单线程仿真 / 单元测试空桩) ------------------------*/
/**
  * @brief  空桩：进入临界区为空操作，返回固定状态字。
  */
static inline uint32_t FOC_CritEnter(void)
{
    return 0U;
}

/**
  * @brief  空桩：退出临界区为空操作。
  */
static inline void FOC_CritExit(uint32_t key)
{
    (void)key;
}

/**
  * @brief  空桩：内存屏障为空操作（单线程无需屏障）。
  */
static inline void FOC_DMB(void)
{
}

#endif /* USE_HAL_DRIVER */

#ifdef __cplusplus
}
#endif

#endif /* ROOKIE_FOC_FRAMEWORK_FOC_PORT_H */