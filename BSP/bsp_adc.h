//
// Created by Administrator on 2026/11/28.
//

#ifndef ROOKIE_FOC_FRAMEWORK_BSP_ADC_H
#define ROOKIE_FOC_FRAMEWORK_BSP_ADC_H

#define ADC_CAL_SKIP_CNT    32U
#define ADC_CAL_AVG_CNT     512U
#define ADC_CAL_TIMEOUT_MS  100U
#define ADC_OFFSET_MIN      1500.0f
#define ADC_OFFSET_MAX      2600.0f

#include <stdbool.h>
#include <stdint.h>

// 对应 adc.c 中 6 个常规通道的 Rank 顺序
typedef enum {
    ADC_REG_VBUS = 0,   // Rank1: IN11 (PC5)  母线电压
    ADC_REG_TEMP,       // Rank2: IN15 (PB15) NTC 温度
    ADC_REG_POT,        // Rank3: IN12 (PB2)  电位器
    ADC_REG_AUX1,       // Rank4: IN5  (PC4)  预留模拟通道
    ADC_REG_AUX2,       // Rank5: IN4  (PA7)  预留模拟通道
    ADC_REG_AUX3,       // Rank6: IN13 (PA5)  预留模拟通道
    ADC_REG_COUNT
} AdcRegularChannel;

/**
 * @brief 启动 ADC2 硬件校准、常规 DMA、注入中断，并完成电流零偏校准。
 * @note  调用前必须保证：1) 门极驱动已关闭；2) TIM1 和 TIM2 已启动。
 * @return true 校准成功；false 超时或零偏异常。
 */
bool Bsp_ADC_Init(void);
/** @brief 20kHz 注入转换完成中断里调用：读取并更新最新原始电流码值。 */
void Bsp_ADC_OnInjectedIRQ(void);
/** @brief 获取当前三相相电流 (A)。B 相由基尔霍夫定律 ib = -ia - ic 算出。 */
void Bsp_ADC_GetCurrent(float *ia, float *ib, float *ic);
/** @brief 获取当前母线电压 (V)。 */
float Bsp_ADC_GetVbus(void);
/** @brief 获取任意常规通道的 12 位原始码值（0~4095）。 */
uint16_t Bsp_ADC_GetRegularRaw(AdcRegularChannel ch);
/** @brief 调试查看零偏码值是否正常（理想应在 2048 附近）。 */
void Bsp_ADC_GetOffsets(float *off_a, float *off_c);

#endif //ROOKIE_FOC_FRAMEWORK_BSP_ADC_H