//
// Created by Administrator on 2026/11/28.
//

#ifndef ROOKIE_FOC_FRAMEWORK_DEBUG_VOFA_H
#define ROOKIE_FOC_FRAMEWORK_DEBUG_VOFA_H

#include "motor.h"

/**
 * @brief 通过 USART3 DMA 发送一帧 VOFA+ JustFloat 波形数据（非阻塞，忙则跳过）。
 * @note  通道顺序：[0]vel_ref [1]speed_rpm [2]target_iq [3]iq
 *                  [4]id      [5]target_pos [6]total_pos [7]vbus
 */
void Debug_Vofa_Send(const Motor_t *m);

#endif //ROOKIE_FOC_FRAMEWORK_DEBUG_VOFA_H