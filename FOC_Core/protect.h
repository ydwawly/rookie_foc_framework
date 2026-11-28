//
// Created by Administrator on 2026/11/28.
//

#ifndef ROOKIE_FOC_FRAMEWORK_PROTECT_H
#define ROOKIE_FOC_FRAMEWORK_PROTECT_H

#define VBUS_DEBOUNCE_MS  3U

#include <stdbool.h>
#include <stdint.h>

// 仅保留物理级故障标志（位掩码）
typedef enum {
    FAULT_NONE        = 0U,
    FAULT_OVERCURRENT = (1U << 0),  // 相电流硬过流 (20kHz 立即关断)
    FAULT_OVERVOLT    = (1U << 1),  // 母线过压 (1kHz 去抖)
    FAULT_UNDERVOLT   = (1U << 2),  // 母线欠压 (1kHz 去抖)
    FAULT_OVERTEMP    = (1U << 3),  // 驱动/电机过温 (预留主循环)
    FAULT_ENC_TIMEOUT = (1U << 4)   // 闭环运行期编码器失联 (1kHz)
} FaultFlags_t;

// 前向声明，避免头文件循环依赖
struct Motor_s;
/** @brief 20kHz 快环保护：检查三相瞬时过流。返回 true 表示触发故障。 */
bool Protect_CheckFast(struct Motor_s *m);
/** @brief 1kHz 慢环保护：检查母线过压/欠压（3ms 去抖）及编码器超时。 */
bool Protect_CheckSlow(struct Motor_s *m);
/** @brief 清除内部去抖计数器（在解除故障或重启时调用）。 */
void Protect_Reset(void);


#endif //ROOKIE_FOC_FRAMEWORK_PROTECT_H