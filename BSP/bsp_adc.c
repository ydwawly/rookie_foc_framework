//
// Created by Administrator on 2026/11/28.
//

#include "bsp_adc.h"
#include "motor_config.h"
#include "adc.h"

// 常规组 6 通道 DMA 循环缓冲（1kHz 由 TIM2 触发自动刷新）
static volatile uint16_t reg_dma_buf[ADC_REG_COUNT];
// 注入组 2 通道最新原始码值（20kHz 由 TIM1_CH4 触发）
static volatile uint16_t raw_ia = 2048U;
static volatile uint16_t raw_ic = 2048U;
static float offset_a = 2048.0f;
static float offset_c = 2048.0f;
// 仅初始化校准阶段使用的计数变量
static volatile uint32_t cal_cnt = 0U;
static volatile uint32_t cal_sum_a = 0U;
static volatile uint32_t cal_sum_c = 0U;
static volatile bool     cal_done = false;

bool Bsp_ADC_Init(void)
{
    cal_done  = false;
    cal_cnt   = 0U;
    cal_sum_a = 0U;
    cal_sum_c = 0U;
    // 1. ADC 内部自校准
    if (HAL_ADCEx_Calibration_Start(&hadc2, ADC_SINGLE_ENDED) != HAL_OK)
        return false;
    // 2. 启动 6 通道常规组循环 DMA（长度必须与 CubeMX 的 NbrOfConversion=6 一致）
    if (HAL_ADC_Start_DMA(&hadc2, (uint32_t *)reg_dma_buf, ADC_REG_COUNT) != HAL_OK)
        return false;
    // 3. 启动 2 通道注入组中断
    if (HAL_ADCEx_InjectedStart_IT(&hadc2) != HAL_OK)
        return false;
    // 4. 等待注入中断采满 512 点零电流样本
    uint32_t t0 = HAL_GetTick();
    while (!cal_done)
    {
        if ((HAL_GetTick() - t0) > ADC_CAL_TIMEOUT_MS)
            return false;
    }
    offset_a = (float)cal_sum_a / (float)ADC_CAL_AVG_CNT;
    offset_c = (float)cal_sum_c / (float)ADC_CAL_AVG_CNT;
    // 5. 简单检查运放中点是否在合理区间（正常约 1.65V -> 2048）
    if (offset_a < ADC_OFFSET_MIN || offset_a > ADC_OFFSET_MAX ||
        offset_c < ADC_OFFSET_MIN || offset_c > ADC_OFFSET_MAX)
        return false;

    return true;
}

void Bsp_ADC_OnInjectedIRQ(void)
{
    raw_ia = (uint16_t)ADC2->JDR1;
    raw_ic = (uint16_t)ADC2->JDR2;

    if (cal_done) return;

    cal_cnt++;
    if (cal_cnt <= ADC_CAL_SKIP_CNT) return;

    cal_sum_a += raw_ia;
    cal_sum_c += raw_ic;
    if (cal_cnt >= (ADC_CAL_SKIP_CNT + ADC_CAL_AVG_CNT))
        cal_done = true;
}

void Bsp_ADC_GetCurrent(float *ia, float *ib, float *ic)
{
    float a = ADC_IA_SIGN * ((float)raw_ia - offset_a) * ADC_CURRENT_SCALE;
    float c = ADC_IC_SIGN * ((float)raw_ic - offset_c) * ADC_CURRENT_SCALE;
    *ia = a;
    *ic = c;
    *ib = -a - c;
}

float Bsp_ADC_GetVbus(void)
{
    return (float)reg_dma_buf[ADC_REG_VBUS] * ADC_VBUS_SCALE;
}

uint16_t Bsp_ADC_GetRegularRaw(AdcRegularChannel ch)
{
    if (ch >= ADC_REG_COUNT) return 0U;
    return reg_dma_buf[ch];
}

void Bsp_ADC_GetOffsets(float *off_a, float *off_c)
{
    if (off_a) *off_a = offset_a;
    if (off_c) *off_c = offset_c;
}