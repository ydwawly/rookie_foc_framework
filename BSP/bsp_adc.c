/**
  ******************************************************************************
  * @file    bsp_adc.c
  * @brief   ADC 板级驱动实现。
  *          注入组 20kHz 采样 A/C 相电流（B 相由基尔霍夫定律合成），
  *          常规组 1kHz DMA 循环刷新母线电压等 6 路慢速模拟量。
  * @note    初始化时阻塞等待 2048 点零电流样本完成零偏校准，
  *          调用前必须保证门极驱动已关闭。
  ******************************************************************************
  */

/* Includes ------------------------------------------------------------------*/
#include "bsp_adc.h"
#include "motor_config.h"
#include "adc.h"

/* Private variables ---------------------------------------------------------*/
static volatile uint16_t reg_dma_buf[ADC_REG_COUNT]; /*!< 常规组 6 通道 DMA 循环缓冲（1kHz 由 TIM2 触发自动刷新） */
static volatile uint16_t raw_ia = 2048U; /*!< 注入组 A 相最新原始码值（20kHz 由 TIM1_CH4 触发） */
static volatile uint16_t raw_ic = 2048U; /*!< 注入组 C 相最新原始码值 */
static float offset_a = 2048.0f; /*!< A 相零偏码值（校准后更新） */
static float offset_c = 2048.0f; /*!< C 相零偏码值（校准后更新） */

/* 仅初始化校准阶段使用的计数变量 */
static volatile uint32_t cal_cnt = 0U; /*!< 校准采样计数 */
static volatile uint32_t cal_sum_a = 0U; /*!< A 相校准累加和 */
static volatile uint32_t cal_sum_c = 0U; /*!< C 相校准累加和 */
static volatile bool cal_done = false; /*!< 校准完成标志 */

/* Exported functions --------------------------------------------------------*/

/**
  * @brief  启动 ADC2 硬件校准、常规 DMA、注入中断，并完成电流零偏校准。
  * @retval true  校准成功
  * @retval false 超时或零偏异常
  * @note   调用前必须保证：1) 门极驱动已关闭；2) TIM1 和 TIM2 已启动
  */
bool Bsp_ADC_Init(void)
{
    cal_done = false;
    cal_cnt = 0U;
    cal_sum_a = 0U;
    cal_sum_c = 0U;

    /* 1. ADC 内部自校准 */
    if (HAL_ADCEx_Calibration_Start(&hadc2, ADC_SINGLE_ENDED) != HAL_OK)
    {
        return false;
    }

    /* 2. 启动 6 通道常规组循环 DMA（长度必须与 CubeMX 的 NbrOfConversion=6 一致） */
    if (HAL_ADC_Start_DMA(&hadc2, (uint32_t *)reg_dma_buf, ADC_REG_COUNT) != HAL_OK)
    {
        return false;
    }

    /* 3. 启动 2 通道注入组中断 */
    if (HAL_ADCEx_InjectedStart_IT(&hadc2) != HAL_OK)
    {
        return false;
    }

    /* 4. 等待注入中断采满 2048 点零电流样本 */
    uint32_t t0 = HAL_GetTick();
    while (!cal_done)
    {
        if ((HAL_GetTick() - t0) > ADC_CAL_TIMEOUT_MS)
        {
            return false;
        }
    }
    offset_a = (float)cal_sum_a / (float)ADC_CAL_AVG_CNT;
    offset_c = (float)cal_sum_c / (float)ADC_CAL_AVG_CNT;

    /* 5. 简单检查运放中点是否在合理区间（正常约 1.65V -> 2048） */
    if (offset_a < ADC_OFFSET_MIN || offset_a > ADC_OFFSET_MAX ||
        offset_c < ADC_OFFSET_MIN || offset_c > ADC_OFFSET_MAX)
    {
        return false;
    }

    return true;
}

/**
  * @brief  20kHz 注入转换完成中断里调用：读取并更新最新原始电流码值。
  * @retval None
  * @note   校准未完成时同时累加零偏样本
  */
void Bsp_ADC_OnInjectedIRQ(void)
{
    raw_ia = (uint16_t)ADC2->JDR1;
    raw_ic = (uint16_t)ADC2->JDR2;

    if (cal_done)
    {
        return;
    }

    /* 跳过启动瞬态后开始累加 */
    cal_cnt++;
    if (cal_cnt <= ADC_CAL_SKIP_CNT)
    {
        return;
    }

    cal_sum_a += raw_ia;
    cal_sum_c += raw_ic;
    if (cal_cnt >= (ADC_CAL_SKIP_CNT + ADC_CAL_AVG_CNT))
    {
        cal_done = true;
    }
}

/**
  * @brief  获取当前三相相电流 (A)。
  * @param  ia 输出：A 相电流 (A)
  * @param  ib 输出：B 相电流 (A)，由基尔霍夫定律 ib = -ia - ic 算出
  * @param  ic 输出：C 相电流 (A)
  * @retval None
  */
void Bsp_ADC_GetCurrent(float *ia, float *ib, float *ic)
{
    float a = ADC_IA_SIGN * ((float)raw_ia - offset_a) * ADC_CURRENT_SCALE;
    float c = ADC_IC_SIGN * ((float)raw_ic - offset_c) * ADC_CURRENT_SCALE * ADC_IC_GAIN_CORR;
    *ia = a;
    *ic = c;
    *ib = -a - c;
}

/**
  * @brief  获取当前母线电压 (V)。
  * @retval 母线电压 (V)
  */
float Bsp_ADC_GetVbus(void)
{
    return (float)reg_dma_buf[ADC_REG_VBUS] * ADC_VBUS_SCALE;
}

/**
  * @brief  获取任意常规通道的 12 位原始码值（0~4095）。
  * @param  ch 常规通道索引
  * @retval 原始码值；通道非法时返回 0
  */
uint16_t Bsp_ADC_GetRegularRaw(AdcRegularChannel ch)
{
    if (ch >= ADC_REG_COUNT)
    {
        return 0U;
    }
    return reg_dma_buf[ch];
}

/**
  * @brief  调试查看零偏码值是否正常（理想应在 2048 附近）。
  * @param  off_a 输出：A 相零偏码值（可传 NULL 忽略）
  * @param  off_c 输出：C 相零偏码值（可传 NULL 忽略）
  * @retval None
  */
void Bsp_ADC_GetOffsets(float *off_a, float *off_c)
{
    if (off_a)
    {
        *off_a = offset_a;
    }
    if (off_c)
    {
        *off_c = offset_c;
    }
}
