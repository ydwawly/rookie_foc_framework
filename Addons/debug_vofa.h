/**
  ******************************************************************************
  * @file    debug_vofa.h
  * @brief   VOFA+ 上位机波形调试对外接口。
  *          通过 USART3 DMA 非阻塞发送 JustFloat 帧，8 通道波形实时观测。
  ******************************************************************************
  */

/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef ROOKIE_FOC_FRAMEWORK_DEBUG_VOFA_H
#define ROOKIE_FOC_FRAMEWORK_DEBUG_VOFA_H

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include "motor.h"

/* Exported functions --------------------------------------------------------*/
/** @defgroup DEBUG_VOFA_Exported_Functions VOFA 调试对外接口
  * @brief    函数详细说明见 debug_vofa.c 定义处
  * @{
  */
void Debug_Vofa_Send(const Motor_t *m);
/**
  * @}
  */

#ifdef __cplusplus
}
#endif

#endif /* ROOKIE_FOC_FRAMEWORK_DEBUG_VOFA_H */