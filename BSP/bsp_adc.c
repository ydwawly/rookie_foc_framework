/**
  * @file  bsp_adc.c
  * @brief 双 ADC 同步采样驱动实现（20 kHz 注入采样 + 零偏校准 + 1 kHz 常规扫描）
  */

/* Includes */
#include "bsp_adc.h"
#include "motor_config.h"
#include "adc.h"
#include "bsp_config.h"
#include "foc_port.h"
#include "stm32g4xx_ll_adc.h"
#include <math.h>
#include <stdint.h>

/* 私有宏定义 */
#define ADC_CAL_SKIP_CNT 32U /*!< 偏置校准丢弃前段样本数（等待模拟前端稳定） */
#define ADC_CAL_AVG_CNT 2048U /*!< 零电流偏置平均样本数（20 kHz 下约 102 ms） */
#define ADC_CAL_TIMEOUT_MS 300U /*!< 零电流偏置校准超时上限 (ms) */
#define ADC_OFFSET_MIN_LSB 1500.0f /*!< 零电流偏置码值合理下限 (LSB) */
#define ADC_OFFSET_MAX_LSB 2600.0f /*!< 零电流偏置码值合理上限 (LSB) */
#define ADC_REG_CH_CNT 2U /*!< ADC2 常规组通道数：[0] MOS 温度，[1] 电位器 AUX_IN */
#define ADC_REG_DIV_CNT 20U /*!< 常规扫描分频比：20 kHz / 20 = 1 kHz */
#define ADC_REG_WAIT_MAX 5000U /*!< 启动首帧常规扫描轮询上限 */
#define ADC_NTC_RAW_MIN 10U /*!< NTC 短路判据下限 (LSB) */
#define ADC_NTC_RAW_MAX 4085U /*!< NTC 开路判据上限 (LSB) */
#define ADC_TEMP_FAULT_C 150.0f /*!< NTC 开短路时的安全兜底高温 (℃) */
#define ADC_KELVIN_25C 298.15f /*!< 25 ℃ 对应绝对温度 (K) */
#define ADC_KELVIN_0C 273.15f /*!< 0 ℃ 对应绝对温度 (K) */

#define ADC_CURR_SCALE_A (BSP_IA_SIGN * BSP_ADC_CURR_SCALE) /*!< A 相合并电流换算系数 (A/LSB) */
#define ADC_CURR_SCALE_B (BSP_IB_SIGN * BSP_ADC_CURR_SCALE * BSP_IB_GAIN_CORR) /*!< B 相合并电流换算系数 (A/LSB) */
#define ADC_CURR_SCALE_C (BSP_IC_SIGN * BSP_ADC_CURR_SCALE * BSP_IC_GAIN_CORR) /*!< C 相合并电流换算系数 (A/LSB) */

/* 私有变量 */
static volatile uint16_t reg_dma_buf[ADC_REG_CH_CNT]; /*!< ADC2 常规组 DMA 缓冲：[0] 温度，[1] 电位器 */
static volatile uint16_t raw_ia = 2048U; /*!< A 相电流原始码值 (LSB) */
static volatile uint16_t raw_ib = 2048U; /*!< B 相电流原始码值 (LSB) */
static volatile uint16_t raw_ic = 2048U; /*!< C 相电流原始码值 (LSB) */
static volatile uint16_t raw_vbus = 0U; /*!< 母线电压原始码值 (LSB) */

static float offset_a = 2048.0f; /*!< A 相零电流偏置 (LSB) */
static float offset_b = 2048.0f; /*!< B 相零电流偏置 (LSB) */
static float offset_c = 2048.0f; /*!< C 相零电流偏置 (LSB) */

static volatile uint32_t cal_cnt = 0U; /*!< 偏置校准已接收样本计数 */
static volatile uint32_t cal_sum_a = 0U; /*!< A 相偏置累加和 */
static volatile uint32_t cal_sum_b = 0U; /*!< B 相偏置累加和 */
static volatile uint32_t cal_sum_c = 0U; /*!< C 相偏置累加和 */
static uint16_t adc_ntc_overtemp_raw; /*!< 65 ℃ 对应的 NTC 码值上限 */
static volatile float cached_temp_c = ADC_TEMP_FAULT_C;
static volatile bool cal_done = false; /*!< 零电流偏置校准完成标志 */
static uint8_t reg_div = 0U; /*!< 1 kHz 常规扫描软件分频计数 */

/* 对外函数 */

/**
  * @brief  初始化双 ADC：执行自校准、启动同步注入采样并完成零电流偏置校准
  * @note   阻塞等待 2048 点零偏平均（约 104 ms），超时或偏置越界返回 false
  * @retval true 初始化与偏置校准通过；false 外设启动失败、超时或偏置异常
  */
bool Bsp_ADC_Init(void)
{
    cal_done = false;
    cal_cnt = 0U;
    cal_sum_a = 0U;
    cal_sum_b = 0U;
    cal_sum_c = 0U;
    reg_div = 0U;

    /* 1. 双 ADC 内部自校准 */
    if (HAL_ADCEx_Calibration_Start(&hadc1, ADC_SINGLE_ENDED) != HAL_OK ||
        HAL_ADCEx_Calibration_Start(&hadc2, ADC_SINGLE_ENDED) != HAL_OK)
    {
        return false;
    }

    /* 2. 启动 ADC2 常规组循环 DMA（关 HT/TC 中断），等首帧扫完防止碰撞 */
    if (HAL_ADC_Start_DMA(&hadc2, (uint32_t *)reg_dma_buf, ADC_REG_CH_CNT) != HAL_OK)
    {
        return false;
    }

    __HAL_DMA_DISABLE_IT(hadc2.DMA_Handle, DMA_IT_HT | DMA_IT_TC);

    uint32_t wait_cnt = ADC_REG_WAIT_MAX;

    while ((LL_ADC_REG_IsConversionOngoing(ADC2) != 0U) && (--wait_cnt > 0U))
    {
    }

    /* 3. 先从(ADC2)后主(ADC1)启动双 ADC 同步注入 */
    ADC1->ISR = ADC_ISR_JEOS | ADC_ISR_JEOC | ADC_ISR_JQOVF | ADC_ISR_OVR;
    ADC2->ISR = ADC_ISR_JEOS | ADC_ISR_JEOC | ADC_ISR_JQOVF | ADC_ISR_OVR;
    if (HAL_ADCEx_InjectedStart(&hadc2) != HAL_OK || HAL_ADCEx_InjectedStart_IT(&hadc1) != HAL_OK)
    {
        return false;
    }

    /* 4. 阻塞等待 2048 点零电流偏置校准完成 */
    uint32_t start_ms = HAL_GetTick();

    while (!cal_done)
    {
        if ((HAL_GetTick() - start_ms) > ADC_CAL_TIMEOUT_MS)
        {
            return false;
        }
    }

    offset_a = (float)cal_sum_a / (float)ADC_CAL_AVG_CNT;
    offset_b = (float)cal_sum_b / (float)ADC_CAL_AVG_CNT;
    offset_c = (float)cal_sum_c / (float)ADC_CAL_AVG_CNT;

    float threshold_k = PROTECT_TEMP_MAX_C + ADC_KELVIN_0C;
    float threshold_r = BSP_NTC_R25_OHM *
        expf(BSP_NTC_BETA * ((1.0f / threshold_k) - (1.0f / ADC_KELVIN_25C)));
    adc_ntc_overtemp_raw = (uint16_t)(BSP_ADC_MAX_CODE * threshold_r /
                                    (BSP_NTC_PULLUP_OHM + threshold_r));
    Bsp_ADC_UpdateTempC();
    return (offset_a >= ADC_OFFSET_MIN_LSB && offset_a <= ADC_OFFSET_MAX_LSB &&
            offset_b >= ADC_OFFSET_MIN_LSB && offset_b <= ADC_OFFSET_MAX_LSB &&
            offset_c >= ADC_OFFSET_MIN_LSB && offset_c <= ADC_OFFSET_MAX_LSB);
}

/**
  * @brief 20 kHz 注入完成中断处理：锁存四路码值，推进偏置校准或触发 1 kHz 常规扫描
  * @note  由 ADC1_2_IRQHandler 在 JEOS 置位时调用
  */
void Bsp_ADC_OnInjectedIRQ(void)
{
    /* Rank1 同步采样 (IA, IB)，Rank2 同步采样 (IC, VBUS) */
    raw_ia = (uint16_t)ADC1->JDR1;
    raw_ib = (uint16_t)ADC2->JDR1;
    raw_ic = (uint16_t)ADC1->JDR2;
    raw_vbus = (uint16_t)ADC2->JDR2;

    if (!cal_done)
    {
        if (++cal_cnt > ADC_CAL_SKIP_CNT)
        {
            cal_sum_a += raw_ia;
            cal_sum_b += raw_ib;
            cal_sum_c += raw_ic;
            if (cal_cnt >= (ADC_CAL_SKIP_CNT + ADC_CAL_AVG_CNT))
            {
                FOC_DMB();
                cal_done = true;
            }
        }

        return;
    }

    /* 20 分频驱动 1 kHz 温度与电位器扫描（波峰后触发，距下拍波峰余 >43 us） */
    if (++reg_div >= ADC_REG_DIV_CNT)
    {
        reg_div = 0U;
        if (LL_ADC_REG_IsConversionOngoing(ADC2) == 0U)
        {
            ADC2->ISR = ADC_ISR_EOC | ADC_ISR_EOS | ADC_ISR_OVR;
            LL_ADC_REG_StartConversion(ADC2);
        }
    }
}

/**
  * @brief 读取三相相电流物理值（含零和投影抑制共模开关噪声）
  * @param ia_a A 相电流输出指针 (A)
  * @param ib_a B 相电流输出指针 (A)
  * @param ic_a C 相电流输出指针 (A)
  */
void Bsp_ADC_GetCurrent(float *ia_a, float *ib_a, float *ic_a)
{
    float cur_a = ((float)raw_ia - offset_a) * ADC_CURR_SCALE_A;
    float cur_b = ((float)raw_ib - offset_b) * ADC_CURR_SCALE_B;
    float cur_c = ((float)raw_ic - offset_c) * ADC_CURR_SCALE_C;

    /* 三低边对称零和投影：扣除三相共模偏置 */
    float avg_a = (cur_a + cur_b + cur_c) * (1.0f / 3.0f);

    *ia_a = cur_a - avg_a;
    *ib_a = cur_b - avg_a;
    *ic_a = cur_c - avg_a;
}

/**
  * @brief  读取直流母线电压物理值
  * @retval 母线电压 (V)
  */
float Bsp_ADC_GetVbus(void)
{
    return (float)raw_vbus * BSP_ADC_VBUS_SCALE;
}

/**
  * @brief 在主循环按 NTC B 值方程更新温度缓存
  */
void Bsp_ADC_UpdateTempC(void)
{
    uint16_t raw = reg_dma_buf[0];

    if (raw < ADC_NTC_RAW_MIN || raw > ADC_NTC_RAW_MAX)
    {
        cached_temp_c = ADC_TEMP_FAULT_C;
        return;
    }

    float r_ntc_ohm = BSP_NTC_PULLUP_OHM * (float)raw / (BSP_ADC_MAX_CODE - (float)raw);
    float inv_temp_k = (1.0f / ADC_KELVIN_25C) + logf(r_ntc_ohm / BSP_NTC_R25_OHM) / BSP_NTC_BETA;

    cached_temp_c = (1.0f / inv_temp_k) - ADC_KELVIN_0C;
}

/**
  * @brief 读取温度缓存，原始码值表明过温或 NTC 开短路时立即返回故障温度
  * @retval MOS 温度 (℃)
  */
float Bsp_ADC_GetTempC(void)
{
    uint16_t raw = reg_dma_buf[0];
    return (raw > adc_ntc_overtemp_raw && raw <= ADC_NTC_RAW_MAX) ? cached_temp_c : ADC_TEMP_FAULT_C;
}

/**
  * @brief  读取板载电位器 (PC5) 的归一化模拟量
  * @retval 归一化位置 [0.0f, 1.0f]
  */
float Bsp_ADC_GetAuxNorm(void)
{
    return (float)reg_dma_buf[1] / BSP_ADC_MAX_CODE;
}
