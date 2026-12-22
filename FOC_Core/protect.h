/**
  * @file protect.h
  * @brief 物理级保护模块（过流 / 过欠压 / 过温 / 编码器失联 / 底层异常）
  */

#ifndef PROTECT_H
#define PROTECT_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdbool.h>
#include <stdint.h>

#define PROTECT_VBUS_DEBOUNCE_MS 3U /*!< 母线过欠压去抖次数（1 kHz 调用即 3 ms） */
#define PROTECT_TEMP_DEBOUNCE_MS 100U /*!< MOS 过温去抖次数 (ms) */

typedef enum
{
    FAULT_NONE = 0U, /*!< 无故障 */
    FAULT_OVERCURRENT = (1U << 0), /*!< 20 kHz 软过流或硬件比较器跳闸 */
    FAULT_OVERVOLT = (1U << 1), /*!< 1 kHz 母线过压 */
    FAULT_UNDERVOLT = (1U << 2), /*!< 1 kHz 母线欠压 */
    FAULT_OVERTEMP = (1U << 3), /*!< 1 kHz MOS 过温 */
    FAULT_SENSOR_LOST = (1U << 4), /*!< 1 kHz 编码器失联 */
    FAULT_PWM_INVALID = (1U << 5), /*!< 占空比 NaN/Inf/越界，底层已强关功率级 */
    FAULT_ADC_OVERRUN = (1U << 6), /*!< ADC 注入队列溢出 (JQOVF) */
    FAULT_OVERSPEED = (1U << 7), /*!< 机械超速 */
    FAULT_STALL = (1U << 8) /*!< 闭环堵转 */
} FaultFlags_t;

void Protect_Reset(void);
uint16_t Protect_CheckFast(float ia, float ib, float ic);
uint16_t Protect_CheckSlow(float vbus, float temp_c, bool enc_lost,
                           float speed_rpm, float id, float iq, bool closed_loop);

#ifdef __cplusplus
}
#endif

#endif /* PROTECT_H */
