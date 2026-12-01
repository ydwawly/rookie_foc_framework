/**
  ******************************************************************************
  * @file    bsp_adc.h
  * @brief   ADC 板级驱动对外接口（ADC2：注入组电流 + 常规组 DMA）。
  *           + 注入组：TIM1_CH4 20kHz 触发，采样 A/C 两相电流
  *           + 常规组：TIM2 1kHz 触发，DMA 循环搬运 6 通道（母线/温度等）
  *           + 上电电流零偏校准（2048 点平均 + 中点合理性检查）
  ******************************************************************************
  */

/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef ROOKIE_FOC_FRAMEWORK_BSP_ADC_H
#define ROOKIE_FOC_FRAMEWORK_BSP_ADC_H

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include <stdbool.h>
#include <stdint.h>

/* Exported constants --------------------------------------------------------*/
/** @defgroup BSP_ADC_Exported_Constants 零偏校准参数
  * @{
  */
#define ADC_CAL_SKIP_CNT 32U /*!< 校准起始丢弃点数：跳过启动瞬态 */
#define ADC_CAL_AVG_CNT 2048U /*!< 零偏平均采样点数 */
#define ADC_CAL_TIMEOUT_MS 200U /*!< 校准等待超时 (ms) */
#define ADC_OFFSET_MIN 1500.0f /*!< 零偏码值合理下限（运放中点约 1.65V → 2048） */
#define ADC_OFFSET_MAX 2600.0f /*!< 零偏码值合理上限 */
/**
  * @}
  */

/* Exported types ------------------------------------------------------------*/
/**
  * @brief 常规组通道索引，对应 adc.c 中 6 个常规通道的 Rank 顺序
  */
typedef enum
{
    ADC_REG_VBUS = 0, /*!< Rank1: IN11 (PC5) 母线电压 */
    ADC_REG_TEMP, /*!< Rank2: IN15 (PB15) NTC 温度 */
    ADC_REG_POT, /*!< Rank3: IN12 (PB2) 电位器 */
    ADC_REG_AUX1, /*!< Rank4: IN5 (PC4) 预留模拟通道 */
    ADC_REG_AUX2, /*!< Rank5: IN4 (PA7) 预留模拟通道 */
    ADC_REG_AUX3, /*!< Rank6: IN13 (PA5) 预留模拟通道 */
    ADC_REG_COUNT /*!< 常规通道总数 */
} AdcRegularChannel;

/* Exported functions --------------------------------------------------------*/
/** @defgroup BSP_ADC_Exported_Functions ADC 板级驱动对外接口
  * @brief    函数详细说明见 bsp_adc.c 定义处
  * @{
  */
bool Bsp_ADC_Init(void);
void Bsp_ADC_OnInjectedIRQ(void);
void Bsp_ADC_GetCurrent(float *ia, float *ib, float *ic);
float Bsp_ADC_GetVbus(void);
uint16_t Bsp_ADC_GetRegularRaw(AdcRegularChannel ch);
void Bsp_ADC_GetOffsets(float *off_a, float *off_c);
/**
  * @}
  */

#ifdef __cplusplus
}
#endif

#endif /* ROOKIE_FOC_FRAMEWORK_BSP_ADC_H */
